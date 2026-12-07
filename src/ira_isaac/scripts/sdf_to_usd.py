#!/usr/bin/env python3
# Copyright 2026 Harshavardhan Sekar. Apache-2.0
"""Convert an SDF world into a USD stage for Isaac Sim.

The SDF worlds in ira_gazebo are the single source of truth for scene
geometry. Rather than hand-author the warehouse and the crop field a second
time in USD -- and have the two drift apart -- this converts them.

Consequences worth stating: a geometry fix made once applies to Gazebo, to
Isaac Sim, and to the occupancy prior that ira_gazebo/world_to_map.py
rasterises from the same SDF. Three consumers, one source.

Runs with plain `usd-core` from PyPI; it does NOT need Isaac Sim installed:

    python3 sdf_to_usd.py --world ../ira_gazebo/worlds/warehouse.sdf \
        --out usd/warehouse.usda

Non-static SDF models become dynamic rigid bodies with mass, so a pallet
nudged by the robot moves in Isaac exactly as it does in Gazebo.
"""

import argparse
import os
import sys
import xml.etree.ElementTree as ET


def _floats(text, count, default=0.0):
    """Parse a whitespace-separated float list, padded to `count`."""
    parts = (text or '').split()
    out = []
    for i in range(count):
        try:
            out.append(float(parts[i]))
        except (IndexError, ValueError):
            out.append(default)
    return out


class Box:
    """One box collision, resolved into world coordinates."""

    def __init__(self, name, static, pos, size, rgba, mass):
        self.name = name
        self.static = static
        self.pos = pos          # (x, y, z) centre, metres
        self.size = size        # (sx, sy, sz), metres
        self.rgba = rgba        # (r, g, b, a) 0-1
        self.mass = mass


def sanitize(name):
    """USD prim names must be valid identifiers."""
    out = ''.join(c if (c.isalnum() or c == '_') else '_' for c in name)
    return ('_' + out) if (not out or out[0].isdigit()) else out


def parse_world(sdf_path):
    """Extract every box collision from an SDF world.

    Handles both model layouts the worlds use: one model per object with the
    pose on the model, and one model per crop row holding many posed
    collisions in a single link.
    """
    root = ET.parse(sdf_path).getroot()
    world = root.find('world')
    if world is None:
        raise ValueError(f'{sdf_path}: no <world> element')

    boxes = []
    ground_rgba = (0.3, 0.3, 0.32, 1.0)
    datum = None

    sph = world.find('spherical_coordinates')
    if sph is not None:
        lat = sph.find('latitude_deg')
        lon = sph.find('longitude_deg')
        if lat is not None and lon is not None:
            datum = (float(lat.text), float(lon.text))

    for model in world.findall('model'):
        name = model.get('name', 'model')
        static_el = model.find('static')
        is_static = (static_el is not None and
                     str(static_el.text).strip().lower() in ('true', '1'))

        if name == 'ground_plane':
            amb = model.find('./link/visual/material/ambient')
            if amb is not None:
                ground_rgba = tuple(_floats(amb.text, 4, 1.0))
            continue

        mx, my, mz = _floats(
            model.find('pose').text if model.find('pose') is not None else '',
            3)

        mass_el = model.find('./link/inertial/mass')
        mass = float(mass_el.text) if mass_el is not None else 10.0

        rgba = (0.5, 0.5, 0.5, 1.0)
        amb = model.find('./link/visual/material/ambient')
        if amb is not None:
            rgba = tuple(_floats(amb.text, 4, 1.0))

        for link in model.findall('link'):
            # A row model carries the colour on each visual, not on the link.
            for idx, col in enumerate(link.findall('collision')):
                size_el = col.find('./geometry/box/size')
                if size_el is None:
                    continue
                sx, sy, sz = _floats(size_el.text, 3, 1.0)

                cx, cy, cz = mx, my, mz
                cp = col.find('pose')
                if cp is not None:
                    px, py, pz = _floats(cp.text, 3)
                    cx, cy, cz = mx + px, my + py, mz + pz

                vis_rgba = rgba
                vis = link.findall('visual')
                if idx < len(vis):
                    a = vis[idx].find('./material/ambient')
                    if a is not None:
                        vis_rgba = tuple(_floats(a.text, 4, 1.0))

                suffix = f'_{idx}' if len(link.findall('collision')) > 1 else ''
                boxes.append(
                    Box(f'{name}{suffix}', is_static, (cx, cy, cz),
                        (sx, sy, sz), vis_rgba, mass))

    if not boxes:
        raise ValueError(f'{sdf_path}: no box collisions found')
    return boxes, ground_rgba, datum


def build_stage(boxes, ground_rgba, datum, out_path, ground_size=200.0,
                static_friction=1.0, dynamic_friction=0.9):
    """Author the USD stage. Imported here so --help works without pxr."""
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

    stage = Usd.Stage.CreateNew(out_path)
    # Isaac Sim works in metres with Z up; set both explicitly or the
    # importer silently applies a 100x centimetre scale.
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetTimeCodesPerSecond(60.0)

    world = UsdGeom.Xform.Define(stage, '/World')
    stage.SetDefaultPrim(world.GetPrim())

    scene = UsdPhysics.Scene.Define(stage, '/World/PhysicsScene')
    scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0.0, 0.0, -1.0))
    scene.CreateGravityMagnitudeAttr().Set(9.81)

    looks = UsdGeom.Scope.Define(stage, '/World/Looks')
    material_cache = {}

    def material_for(rgba):
        key = tuple(round(c, 3) for c in rgba[:3])
        if key in material_cache:
            return material_cache[key]
        name = 'mat_' + '_'.join(f'{int(c * 255):03d}' for c in key)
        path = f'{looks.GetPath()}/{name}'
        mat = UsdShade.Material.Define(stage, path)
        shader = UsdShade.Shader.Define(stage, f'{path}/Shader')
        shader.CreateIdAttr('UsdPreviewSurface')
        shader.CreateInput(
            'diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*key))
        shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(0.6)
        shader.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(0.0)
        mat.CreateSurfaceOutput().ConnectToSource(
            shader.ConnectableAPI(), 'surface')
        material_cache[key] = mat
        return mat

    # Physics material: the SDF friction values live on the ground plane.
    phys_mat_path = '/World/Looks/PhysicsMaterial'
    phys_mat = UsdPhysics.MaterialAPI.Apply(
        UsdShade.Material.Define(stage, phys_mat_path).GetPrim())
    phys_mat.CreateStaticFrictionAttr().Set(static_friction)
    phys_mat.CreateDynamicFrictionAttr().Set(dynamic_friction)
    phys_mat.CreateRestitutionAttr().Set(0.0)

    # ---- ground plane ----
    ground = UsdGeom.Mesh.Define(stage, '/World/GroundPlane')
    h = ground_size / 2.0
    ground.CreatePointsAttr([
        Gf.Vec3f(-h, -h, 0.0), Gf.Vec3f(h, -h, 0.0),
        Gf.Vec3f(h, h, 0.0), Gf.Vec3f(-h, h, 0.0)])
    ground.CreateFaceVertexCountsAttr([4])
    ground.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    ground.CreateNormalsAttr([Gf.Vec3f(0, 0, 1)] * 4)
    ground.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    ground.CreateExtentAttr([Gf.Vec3f(-h, -h, 0.0), Gf.Vec3f(h, h, 0.0)])
    UsdPhysics.CollisionAPI.Apply(ground.GetPrim())
    UsdShade.MaterialBindingAPI(ground.GetPrim()).Bind(
        material_for(ground_rgba))
    UsdShade.MaterialBindingAPI(ground.GetPrim()).Bind(
        UsdShade.Material(stage.GetPrimAtPath(phys_mat_path)),
        UsdShade.Tokens.weakerThanDescendants, 'physics')

    # ---- scene geometry ----
    statics = UsdGeom.Xform.Define(stage, '/World/Static')
    movables = UsdGeom.Xform.Define(stage, '/World/Movable')

    used = set()
    n_static = n_dynamic = 0
    for b in boxes:
        parent = statics if b.static else movables
        base = sanitize(b.name)
        name = base
        k = 1
        while name in used:
            name = f'{base}_{k}'
            k += 1
        used.add(name)

        cube = UsdGeom.Cube.Define(stage, f'{parent.GetPath()}/{name}')
        # A UsdGeom.Cube is 2 units across, so size/2 is the scale.
        cube.CreateSizeAttr(2.0)
        cube.CreateExtentAttr([Gf.Vec3f(-1, -1, -1), Gf.Vec3f(1, 1, 1)])
        xf = UsdGeom.Xformable(cube)
        xf.AddTranslateOp().Set(Gf.Vec3d(*b.pos))
        xf.AddScaleOp().Set(
            Gf.Vec3f(b.size[0] / 2.0, b.size[1] / 2.0, b.size[2] / 2.0))

        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
        if not b.static:
            # Dynamic: the robot can push it, which is what makes the
            # lifelong-mapping scenario real rather than scripted.
            UsdPhysics.RigidBodyAPI.Apply(cube.GetPrim())
            UsdPhysics.MassAPI.Apply(cube.GetPrim()).CreateMassAttr().Set(
                b.mass)
            n_dynamic += 1
        else:
            n_static += 1

        UsdShade.MaterialBindingAPI(cube.GetPrim()).Bind(material_for(b.rgba))
        UsdShade.MaterialBindingAPI(cube.GetPrim()).Bind(
            UsdShade.Material(stage.GetPrimAtPath(phys_mat_path)),
            UsdShade.Tokens.weakerThanDescendants, 'physics')

    # ---- lighting ----
    from pxr import UsdLux
    dome = UsdLux.DomeLight.Define(stage, '/World/Lights/DomeLight')
    dome.CreateIntensityAttr(900.0)
    sun = UsdLux.DistantLight.Define(stage, '/World/Lights/Sun')
    sun.CreateIntensityAttr(2200.0)
    sun.CreateAngleAttr(0.53)
    UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(-55.0, 0.0, 35.0))

    # Record the geodetic datum so the GNSS bridge can use the same one the
    # SDF declares, rather than a second hard-coded copy.
    if datum is not None:
        world.GetPrim().CreateAttribute(
            'ira:datumLatitude', Sdf.ValueTypeNames.Double).Set(datum[0])
        world.GetPrim().CreateAttribute(
            'ira:datumLongitude', Sdf.ValueTypeNames.Double).Set(datum[1])

    stage.GetRootLayer().Save()
    return {'static': n_static, 'dynamic': n_dynamic,
            'materials': len(material_cache), 'datum': datum}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--world', required=True, help='input .sdf world')
    ap.add_argument('--out', required=True, help='output .usda / .usd stage')
    ap.add_argument('--ground-size', type=float, default=200.0)
    ap.add_argument('--static-friction', type=float, default=1.0)
    ap.add_argument('--dynamic-friction', type=float, default=0.9)
    args = ap.parse_args(argv)

    boxes, ground_rgba, datum = parse_world(args.world)
    out = os.path.abspath(args.out)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    if os.path.exists(out):
        os.remove(out)

    try:
        stats = build_stage(
            boxes, ground_rgba, datum, out, args.ground_size,
            args.static_friction, args.dynamic_friction)
    except ImportError:
        print('this needs the USD python bindings: pip install usd-core',
              file=sys.stderr)
        return 1

    print(f'{args.world} -> {out}')
    print(f'  {len(boxes)} boxes: {stats["static"]} static, '
          f'{stats["dynamic"]} dynamic')
    print(f'  {stats["materials"]} materials, datum {stats["datum"]}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
