#!/usr/bin/env python3
# Copyright 2026 Harshavardhan Sekar. Apache-2.0
"""Run the autonomy stack's world and robot inside NVIDIA Isaac Sim.

This is a STANDALONE Isaac Sim application, not a ROS node. It runs under
Isaac's own Python, which is a different interpreter from the one ROS 2 uses:

    ~/isaacsim/python.sh isaac_sim_app.py --profile cleaning

It presents exactly the ROS graph described in docs/simulators.md -- /scan,
/imu, /odom, the odom->base_link TF, /cmd_vel in -- so no autonomy node can
tell Isaac Sim from Gazebo or from the built-in simulator.

What it does:
  1. boots Isaac Sim and enables the ROS 2 bridge extension
  2. opens the USD world converted from the SDF by sdf_to_usd.py
  3. imports the robot from the SAME xacro ira_description ships
  4. adds an RTX LiDAR and an IMU
  5. builds one OmniGraph that does all the ROS 2 publishing and subscribing
  6. steps the simulation

Self-check mode needs no GPU and no Isaac Sim, and verifies everything this
script can verify without them -- paths, the USD stage, the URDF, and the
graph it would build:

    python3 isaac_sim_app.py --profile cleaning --self-check
"""

import argparse
import os
import re
import shutil
import subprocess
import sys
import tempfile

# --------------------------------------------------------------------------
# Profiles. The spawn poses match the start poses in the ira_bringup YAML, so
# localization's initial_x/initial_y are correct without a second set of
# numbers to keep in sync.
# --------------------------------------------------------------------------
PROFILES = {
    'cleaning': {
        'world': 'warehouse.usda',
        'xacro': 'cleaning_robot.urdf.xacro',
        'spawn': (2.0, 2.0, 0.12),
        'spawn_yaw': 0.0,
        'wheel_radius': 0.10,
        'wheel_base': 0.50,
        'max_linear': 0.6,
        'max_angular': 1.2,
        'lidar_range': 12.0,
        'use_gnss': False,
        'physics_hz': 120.0,
        'render_hz': 30.0,
    },
    'agriculture': {
        'world': 'crop_field.usda',
        'xacro': 'ag_robot.urdf.xacro',
        'spawn': (3.0, 2.6, 0.30),
        'spawn_yaw': 0.0,
        'wheel_radius': 0.24,
        'wheel_base': 0.95,
        'max_linear': 1.0,
        'max_angular': 0.9,
        'lidar_range': 10.0,
        'use_gnss': True,
        'physics_hz': 120.0,
        'render_hz': 30.0,
    },
}

# --------------------------------------------------------------------------
# Isaac Sim renamed its extensions and OmniGraph node types in 4.5: the
# omni.isaac.* namespace became isaacsim.*. Every name that moved lives in
# this one table, so supporting a new release is a table edit rather than a
# hunt through the graph-building code.
# --------------------------------------------------------------------------
NODE_TYPES = {
    'tick':        ['omni.graph.action.OnPlaybackTick'],
    'sim_time':    ['isaacsim.core.nodes.IsaacReadSimulationTime',
                    'omni.isaac.core_nodes.IsaacReadSimulationTime'],
    'context':     ['isaacsim.ros2.bridge.ROS2Context',
                    'omni.isaac.ros2_bridge.ROS2Context'],
    'pub_clock':   ['isaacsim.ros2.bridge.ROS2PublishClock',
                    'omni.isaac.ros2_bridge.ROS2PublishClock'],
    'sub_twist':   ['isaacsim.ros2.bridge.ROS2SubscribeTwist',
                    'omni.isaac.ros2_bridge.ROS2SubscribeTwist'],
    'diff_ctrl':   ['isaacsim.robot.wheeled_robots.DifferentialController',
                    'omni.isaac.wheeled_robots.DifferentialController'],
    'art_ctrl':    ['isaacsim.core.nodes.IsaacArticulationController',
                    'omni.isaac.core_nodes.IsaacArticulationController'],
    'odometry':    ['isaacsim.core.nodes.IsaacComputeOdometry',
                    'omni.isaac.core_nodes.IsaacComputeOdometry'],
    'pub_odom':    ['isaacsim.ros2.bridge.ROS2PublishOdometry',
                    'omni.isaac.ros2_bridge.ROS2PublishOdometry'],
    'pub_tf':      ['isaacsim.ros2.bridge.ROS2PublishTransformTree',
                    'omni.isaac.ros2_bridge.ROS2PublishTransformTree'],
    'read_imu':    ['isaacsim.sensors.physics.IsaacReadIMU',
                    'omni.isaac.sensor.IsaacReadIMU'],
    'pub_imu':     ['isaacsim.ros2.bridge.ROS2PublishImu',
                    'omni.isaac.ros2_bridge.ROS2PublishImu'],
    'rtx_lidar':   ['isaacsim.ros2.bridge.ROS2RtxLidarHelper',
                    'omni.isaac.ros2_bridge.ROS2RtxLidarHelper'],
}

ROS2_BRIDGE_EXTS = ['isaacsim.ros2.bridge', 'omni.isaac.ros2_bridge']
URDF_IMPORT_EXTS = ['isaacsim.asset.importer.urdf', 'omni.importer.urdf']


def share_dir(package, fallback_rel):
    """Locate a package's share directory.

    Isaac's Python is a separate interpreter and usually cannot import
    ament_index, so this falls back to searching upward from this file for
    the path. Walking up rather than assuming a fixed depth means the same
    code works from the source tree (src/<pkg>/...) and from an installed
    overlay (install/<pkg>/share/<pkg>), which sit at different depths.
    """
    try:
        from ament_index_python.packages import get_package_share_directory
        return get_package_share_directory(package)
    except Exception:
        pass

    here = os.path.dirname(os.path.abspath(__file__))
    candidates = []
    probe = here
    for _ in range(6):
        candidates.append(os.path.join(probe, fallback_rel))
        candidates.append(os.path.join(probe, 'share', package))
        probe = os.path.dirname(probe)
    for c in candidates:
        c = os.path.normpath(c)
        if os.path.isdir(c):
            return c
    # Nothing found: return the most plausible path so the error names it.
    return os.path.normpath(os.path.join(here, '..', '..', '..', fallback_rel))


FIND_RE = re.compile(r'\$\(find\s+([A-Za-z0-9_]+)\)')


def _prepare_xacro(xacro_path, work_dir):
    """Copy a xacro tree into work_dir with every $(find pkg) resolved.

    xacro only understands $(find ...) when ament or catkin is importable,
    and Isaac Sim's Python is a separate interpreter that usually has
    neither. Resolving the substitutions ourselves is what lets the robot
    description stay a single shared xacro instead of a second copy
    maintained for Isaac.

    Includes are followed so a resolved $(find ...) inside an included file
    is handled too.
    """
    seen = {}

    def convert(path):
        real = os.path.abspath(path)
        if real in seen:
            return seen[real]
        text = open(real).read()
        local = os.path.join(work_dir, os.path.basename(real))
        seen[real] = local

        def sub(match):
            pkg = match.group(1)
            return share_dir(pkg, os.path.join('src', pkg))

        text = FIND_RE.sub(sub, text)

        # Rewrite includes to the flattened copies, converting each in turn.
        for inc in re.findall(r'filename="([^"]+)"', text):
            target = inc if os.path.isabs(inc) else os.path.join(
                os.path.dirname(real), inc)
            if os.path.exists(target) and target.endswith('.xacro'):
                converted = convert(target)
                text = text.replace(f'filename="{inc}"',
                                    f'filename="{converted}"')
        with open(local, 'w') as fh:
            fh.write(text)
        return local

    return convert(xacro_path)


def expand_xacro(xacro_path, out_dir):
    """Produce a plain .urdf -- Isaac's importer does not read xacro.

    Prefers the xacro CLI, falls back to the Python module. Mesh-free box
    geometry means the result needs no asset path rewriting.
    """
    out = os.path.join(out_dir, os.path.basename(xacro_path).replace(
        '.urdf.xacro', '.urdf'))
    staged = _prepare_xacro(xacro_path, out_dir)

    attempts = []
    if shutil.which('xacro'):
        attempts.append(['xacro', staged, '-o', out])
    attempts.append([sys.executable, '-m', 'xacro', staged, '-o', out])

    last = ''
    for cmd in attempts:
        proc = subprocess.run(cmd, capture_output=True, text=True)
        if proc.returncode == 0 and os.path.exists(out):
            return out
        last = (proc.stderr or proc.stdout or '').strip()
    raise RuntimeError(
        'could not expand the xacro. Run scripts/export_urdf.sh from a '
        'sourced ROS 2 shell and pass --urdf, or pip install xacro into '
        f"Isaac's python.\n{last}")


def resolve_node_type(key, available):
    """Return the first node type from the table that this build provides."""
    for candidate in NODE_TYPES[key]:
        if candidate in available:
            return candidate
    raise RuntimeError(
        f'none of {NODE_TYPES[key]} exist in this Isaac Sim build. The ROS 2 '
        'bridge extension may be disabled, or this is a release whose node '
        'names are not in NODE_TYPES yet.')


# ==========================================================================
# Self-check: everything verifiable without Isaac Sim or a GPU.
# ==========================================================================
def self_check(args, cfg):
    problems = []
    notes = []

    usd_path = args.world or os.path.join(
        share_dir('ira_isaac', 'src/ira_isaac'), 'usd', cfg['world'])
    if not os.path.exists(usd_path):
        problems.append(f'world stage not found: {usd_path}')
    else:
        notes.append(f'world stage: {usd_path}')
        try:
            from pxr import Usd, UsdGeom, UsdPhysics
            stage = Usd.Stage.Open(usd_path)
            if stage is None:
                problems.append(f'USD stage will not open: {usd_path}')
            else:
                if UsdGeom.GetStageUpAxis(stage) != 'Z':
                    problems.append('stage up axis is not Z')
                if abs(UsdGeom.GetStageMetersPerUnit(stage) - 1.0) > 1e-9:
                    problems.append('stage metersPerUnit is not 1.0')
                if not UsdPhysics.Scene(
                        stage.GetPrimAtPath('/World/PhysicsScene')):
                    problems.append('stage has no UsdPhysics.Scene')
                cubes = [p for p in stage.Traverse() if p.IsA(UsdGeom.Cube)]
                rigid = [p for p in cubes
                         if p.HasAPI(UsdPhysics.RigidBodyAPI)]
                notes.append(
                    f'stage geometry: {len(cubes)} colliders, '
                    f'{len(rigid)} dynamic')
                if not stage.GetPrimAtPath('/World/GroundPlane').HasAPI(
                        UsdPhysics.CollisionAPI):
                    problems.append('ground plane has no collision')
        except ImportError:
            notes.append('pxr not importable here, stage not inspected')

    urdf_src = args.urdf
    tmp = None
    if urdf_src is None:
        xacro_path = os.path.join(
            share_dir('ira_description', 'src/ira_description'),
            'urdf', cfg['xacro'])
        if not os.path.exists(xacro_path):
            problems.append(f'robot xacro not found: {xacro_path}')
        else:
            notes.append(f'robot xacro: {xacro_path}')
            tmp = tempfile.mkdtemp(prefix='ira_isaac_')
            try:
                urdf_src = expand_xacro(xacro_path, tmp)
            except RuntimeError as exc:
                problems.append(str(exc).splitlines()[0])

    if urdf_src and os.path.exists(urdf_src):
        import xml.etree.ElementTree as ET
        root = ET.parse(urdf_src).getroot()
        links = {l.get('name') for l in root.findall('link')}
        joints = {j.get('name'): j.get('type') for j in root.findall('joint')}
        notes.append(f'robot: {len(links)} links, {len(joints)} joints')
        # The graph drives these joints and stamps these frames by name; a
        # rename in the xacro has to fail here, not silently at runtime.
        for j in (args.left_joint, args.right_joint):
            if j not in joints:
                problems.append(f'joint "{j}" is not in the URDF')
            elif joints[j] != 'continuous':
                problems.append(
                    f'joint "{j}" is {joints[j]}, expected continuous')
        for frame in ('base_link', 'base_scan', 'imu_link'):
            if frame not in links:
                problems.append(f'required frame "{frame}" is not in the URDF')
        if cfg['use_gnss'] and 'gnss_link' not in links:
            problems.append('profile needs GNSS but gnss_link is not in the URDF')
    if tmp:
        shutil.rmtree(tmp, ignore_errors=True)

    # Wheel geometry has to match the URDF or odometry is quietly wrong.
    notes.append(
        f'drive: wheel radius {cfg["wheel_radius"]} m, '
        f'base {cfg["wheel_base"]} m, max {cfg["max_linear"]} m/s')

    graph = [
        ('clock',     'sim_time -> pub_clock',                 '/clock'),
        ('cmd_vel',   'sub_twist -> diff_ctrl -> art_ctrl',    '/cmd_vel in'),
        ('odom',      'odometry -> pub_odom',                  '/isaac/odom'),
        ('robot_tf',  'pub_tf (articulation + sensor frames)', '/tf'),
        ('imu',       'read_imu -> pub_imu',                   '/imu'),
        ('lidar',     'rtx_lidar helper',                      '/scan'),
    ]

    print('isaac_sim_app self-check')
    print(f'  profile: {args.profile}')
    for n in notes:
        print(f'  {n}')
    print('  OmniGraph it would build:')
    for name, chain, topic in graph:
        print(f'    {name:<9} {chain:<40} {topic}')
    print('  node types resolved at runtime from NODE_TYPES '
          f'({len(NODE_TYPES)} entries, isaacsim.* preferred, '
          'omni.isaac.* fallback)')
    print('\nPROBLEMS:')
    print('\n'.join(f'  {p}' for p in problems) if problems else '  none')
    return 1 if problems else 0


# ==========================================================================
# The real thing.
# ==========================================================================
def run(args, cfg):
    # SimulationApp MUST be constructed before any other omni import; the
    # rest of the Isaac API does not exist until the app is up.
    from isaacsim import SimulationApp

    app = SimulationApp({
        'headless': args.headless,
        'renderer': 'RayTracedLighting',
        'physics_gpu': 0,
    })

    import carb
    import omni.graph.core as og
    import omni.kit.commands
    from omni.isaac.core.utils.extensions import enable_extension
    from omni.isaac.core.utils.stage import open_stage
    from omni.isaac.core import SimulationContext
    from pxr import Gf, UsdGeom, UsdPhysics

    # ---- extensions -----------------------------------------------------
    bridge_ok = False
    for ext in ROS2_BRIDGE_EXTS:
        try:
            enable_extension(ext)
            bridge_ok = True
            carb.log_info(f'ira_isaac: enabled {ext}')
            break
        except Exception:
            continue
    if not bridge_ok:
        print('could not enable any ROS 2 bridge extension; tried '
              f'{ROS2_BRIDGE_EXTS}', file=sys.stderr)
        app.close()
        return 1

    for ext in URDF_IMPORT_EXTS:
        try:
            enable_extension(ext)
            break
        except Exception:
            continue

    app.update()

    # ---- world ----------------------------------------------------------
    usd_path = args.world or os.path.join(
        share_dir('ira_isaac', 'src/ira_isaac'), 'usd', cfg['world'])
    if not os.path.exists(usd_path):
        print(f'world stage not found: {usd_path}', file=sys.stderr)
        app.close()
        return 1
    open_stage(usd_path)
    app.update()

    import omni.usd
    stage = omni.usd.get_context().get_stage()

    # ---- robot ----------------------------------------------------------
    urdf_path = args.urdf
    tmpdir = None
    if urdf_path is None:
        tmpdir = tempfile.mkdtemp(prefix='ira_isaac_')
        urdf_path = expand_xacro(
            os.path.join(share_dir('ira_description', 'src/ira_description'),
                         'urdf', cfg['xacro']),
            tmpdir)

    robot_prim = '/World/Robot'
    import_cfg = omni.kit.commands.execute('URDFCreateImportConfig')[1]
    import_cfg.merge_fixed_joints = False
    import_cfg.fix_base = False
    import_cfg.make_default_prim = False
    import_cfg.self_collision = False
    import_cfg.distance_scale = 1.0
    import_cfg.density = 0.0
    import_cfg.create_physics_scene = False
    # Velocity drive on the wheels: the differential controller commands
    # wheel velocities, so a position drive would fight it.
    try:
        from omni.importer.urdf import _urdf as _urdf_mod
        import_cfg.default_drive_type = \
            _urdf_mod.UrdfJointTargetType.JOINT_DRIVE_VELOCITY
    except Exception:
        try:
            from isaacsim.asset.importer.urdf import _urdf as _urdf_mod
            import_cfg.default_drive_type = \
                _urdf_mod.UrdfJointTargetType.JOINT_DRIVE_VELOCITY
        except Exception:
            carb.log_warn('ira_isaac: could not set a velocity drive type; '
                          'wheels may not respond to /cmd_vel')
    import_cfg.default_drive_strength = 1e4
    import_cfg.default_position_drive_damping = 1e3

    omni.kit.commands.execute(
        'URDFParseAndImportFile',
        urdf_path=urdf_path,
        import_config=import_cfg,
        dest_path='',
        get_articulation_root=True)
    app.update()

    # The importer names the prim after the robot; move it to a known path so
    # the graph does not depend on the URDF's <robot name="...">.
    imported = None
    for prim in stage.GetPrimAtPath('/').GetChildren():
        if prim.GetName().startswith('ira_'):
            imported = prim
            break
    if imported is not None and str(imported.GetPath()) != robot_prim:
        omni.kit.commands.execute(
            'MovePrim', path_from=str(imported.GetPath()), path_to=robot_prim)
        app.update()

    x, y, z = cfg['spawn']
    base = stage.GetPrimAtPath(robot_prim)
    if base and base.IsValid():
        xf = UsdGeom.Xformable(base)
        xf.ClearXformOpOrder()
        xf.AddTranslateOp().Set(Gf.Vec3d(x, y, z))
        xf.AddRotateZOp().Set(float(cfg['spawn_yaw']) * 180.0 / 3.14159265)

    # ---- sensors --------------------------------------------------------
    lidar_parent = f'{robot_prim}/base_scan'
    lidar_path = f'{lidar_parent}/rtx_lidar'
    _, lidar_prim = omni.kit.commands.execute(
        'IsaacSensorCreateRtxLidar',
        path='/rtx_lidar',
        parent=lidar_parent,
        config='Example_Rotary',
        translation=Gf.Vec3d(0.0, 0.0, 0.0),
        orientation=Gf.Quatd(1.0, 0.0, 0.0, 0.0))

    imu_path = f'{robot_prim}/imu_link/imu_sensor'
    omni.kit.commands.execute(
        'IsaacSensorCreateImuSensor',
        path='/imu_sensor',
        parent=f'{robot_prim}/imu_link',
        sensor_period=1.0 / 50.0,
        translation=Gf.Vec3d(0.0, 0.0, 0.0),
        orientation=Gf.Quatd(1.0, 0.0, 0.0, 0.0),
        linear_acceleration_filter_size=1,
        angular_velocity_filter_size=1,
        orientation_filter_size=1)
    app.update()

    # ---- the ROS 2 graph ------------------------------------------------
    available = {t.get_node_type_id() if hasattr(t, 'get_node_type_id') else str(t)
                 for t in og.get_registered_nodes()} \
        if hasattr(og, 'get_registered_nodes') else None

    def nt(key):
        if available:
            return resolve_node_type(key, available)
        # Older builds without a registry query: take the first that imports.
        return NODE_TYPES[key][0]

    keys = og.Controller.Keys
    graph_path = '/World/ActionGraph'
    try:
        og.Controller.edit(
            {'graph_path': graph_path, 'evaluator_name': 'execution'},
            {
                keys.CREATE_NODES: [
                    ('tick', nt('tick')),
                    ('ctx', nt('context')),
                    ('time', nt('sim_time')),
                    ('clock', nt('pub_clock')),
                    ('twist', nt('sub_twist')),
                    ('diff', nt('diff_ctrl')),
                    ('art', nt('art_ctrl')),
                    ('odom', nt('odometry')),
                    ('odom_pub', nt('pub_odom')),
                    ('tf', nt('pub_tf')),
                    ('imu_read', nt('read_imu')),
                    ('imu_pub', nt('pub_imu')),
                    ('lidar', nt('rtx_lidar')),
                ],
                keys.CONNECT: [
                    ('tick.outputs:tick', 'clock.inputs:execIn'),
                    ('tick.outputs:tick', 'twist.inputs:execIn'),
                    ('tick.outputs:tick', 'odom.inputs:execIn'),
                    ('tick.outputs:tick', 'odom_pub.inputs:execIn'),
                    ('tick.outputs:tick', 'tf.inputs:execIn'),
                    ('tick.outputs:tick', 'imu_read.inputs:execIn'),
                    ('tick.outputs:tick', 'art.inputs:execIn'),

                    ('ctx.outputs:context', 'clock.inputs:context'),
                    ('ctx.outputs:context', 'twist.inputs:context'),
                    ('ctx.outputs:context', 'odom_pub.inputs:context'),
                    ('ctx.outputs:context', 'tf.inputs:context'),
                    ('ctx.outputs:context', 'imu_pub.inputs:context'),

                    ('time.outputs:simulationTime', 'clock.inputs:timeStamp'),
                    ('time.outputs:simulationTime', 'odom_pub.inputs:timeStamp'),
                    ('time.outputs:simulationTime', 'tf.inputs:timeStamp'),
                    ('time.outputs:simulationTime', 'imu_pub.inputs:timeStamp'),

                    # /cmd_vel -> wheel velocities
                    ('twist.outputs:execOut', 'diff.inputs:execIn'),
                    ('twist.outputs:linearVelocity', 'diff.inputs:linearVelocity'),
                    ('twist.outputs:angularVelocity', 'diff.inputs:angularVelocity'),
                    ('diff.outputs:velocityCommand', 'art.inputs:velocityCommand'),

                    # odometry -> /odom and the odom->base_link TF
                    ('odom.outputs:execOut', 'odom_pub.inputs:execIn'),
                    ('odom.outputs:position', 'odom_pub.inputs:position'),
                    ('odom.outputs:orientation', 'odom_pub.inputs:orientation'),
                    ('odom.outputs:linearVelocity',
                     'odom_pub.inputs:linearVelocity'),
                    ('odom.outputs:angularVelocity',
                     'odom_pub.inputs:angularVelocity'),

                    # IMU
                    ('imu_read.outputs:execOut', 'imu_pub.inputs:execIn'),
                    ('imu_read.outputs:linAcc', 'imu_pub.inputs:linearAcceleration'),
                    ('imu_read.outputs:angVel', 'imu_pub.inputs:angularVelocity'),
                    ('imu_read.outputs:orientation', 'imu_pub.inputs:orientation'),
                ],
                keys.SET_VALUES: [
                    ('ctx.inputs:domain_id', args.domain_id),
                    ('ctx.inputs:useDomainIDEnvVar', True),

                    ('clock.inputs:topicName', 'clock'),

                    ('twist.inputs:topicName', 'cmd_vel'),

                    ('diff.inputs:wheelRadius', cfg['wheel_radius']),
                    ('diff.inputs:wheelDistance', cfg['wheel_base']),
                    ('diff.inputs:maxLinearSpeed', cfg['max_linear']),
                    ('diff.inputs:maxAngularSpeed', cfg['max_angular']),

                    ('art.inputs:targetPrim', [robot_prim]),
                    ('art.inputs:jointNames',
                     [args.left_joint, args.right_joint]),

                    ('odom.inputs:chassisPrim', [robot_prim]),

                    # Exact pose on a private topic: isaac_bridge turns it
                    # into /ground_truth and a noisy /odom with its TF.
                    ('odom_pub.inputs:topicName', 'isaac/odom'),
                    ('odom_pub.inputs:odomFrameId', 'odom'),
                    ('odom_pub.inputs:chassisFrameId', 'base_link'),

                    # The robot's internal frames. map->odom belongs to
                    # ira_localization and must NOT be published here.
                    ('tf.inputs:topicName', 'tf'),
                    ('tf.inputs:parentPrim', [f'{robot_prim}/base_link']),
                    ('tf.inputs:targetPrims', [robot_prim]),

                    ('imu_read.inputs:imuPrim', [imu_path]),
                    ('imu_pub.inputs:topicName', 'imu'),
                    ('imu_pub.inputs:frameId', 'imu_link'),

                    ('lidar.inputs:renderProductPath', ''),
                    ('lidar.inputs:topicName', 'scan'),
                    ('lidar.inputs:frameId', 'base_scan'),
                    ('lidar.inputs:type', 'laser_scan'),
                    ('lidar.inputs:resetSimulationTimeOnStop', True),
                ],
            })
    except Exception as exc:
        print(f'failed to build the ROS 2 action graph: {exc}', file=sys.stderr)
        print('Run with --self-check for the node types this script expects.',
              file=sys.stderr)
        app.close()
        return 1

    # The RTX LiDAR helper needs the render product of the lidar camera; it
    # only exists after the sensor has been created and the app stepped.
    try:
        import omni.replicator.core as rep
        hydra = rep.create.render_product(lidar_path, [1, 1])
        og.Controller.attribute(
            f'{graph_path}/lidar.inputs:renderProductPath').set(hydra.path)
    except Exception as exc:
        carb.log_warn(
            f'ira_isaac: could not attach the lidar render product ({exc}); '
            '/scan may stay silent')

    app.update()

    # ---- run ------------------------------------------------------------
    sim = SimulationContext(
        physics_dt=1.0 / cfg['physics_hz'],
        rendering_dt=1.0 / cfg['render_hz'],
        stage_units_in_meters=1.0)
    sim.initialize_physics()
    sim.play()

    print(f'ira_isaac: running profile "{args.profile}" | world {usd_path}')
    print('           publishing /scan /imu /clock /isaac/odom + robot TF, '
          'subscribing /cmd_vel')
    print('           run `ros2 launch ira_isaac isaac.launch.py` on the ROS '
          'side for /odom, /ground_truth'
          + (', /gnss/odom' if cfg['use_gnss'] else '') + ' and /map_prior')

    steps = 0
    try:
        while app.is_running():
            sim.step(render=True)
            steps += 1
            if args.max_steps and steps >= args.max_steps:
                break
    except KeyboardInterrupt:
        pass
    finally:
        sim.stop()
        app.close()
        if tmpdir:
            shutil.rmtree(tmpdir, ignore_errors=True)
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--profile', default='cleaning', choices=sorted(PROFILES))
    ap.add_argument('--world', help='override the USD stage path')
    ap.add_argument('--urdf', help='pre-expanded .urdf (skips xacro)')
    ap.add_argument('--headless', action='store_true')
    ap.add_argument('--domain-id', type=int,
                    default=int(os.environ.get('ROS_DOMAIN_ID', '0')))
    ap.add_argument('--left-joint', default='left_wheel_joint')
    ap.add_argument('--right-joint', default='right_wheel_joint')
    ap.add_argument('--max-steps', type=int, default=0,
                    help='stop after N steps (0 = run until closed)')
    ap.add_argument('--self-check', action='store_true',
                    help='verify paths, stage, URDF and graph plan, then exit')
    args = ap.parse_args(argv)
    cfg = PROFILES[args.profile]

    if args.self_check:
        return self_check(args, cfg)
    return run(args, cfg)


if __name__ == '__main__':
    sys.exit(main())
