# Copyright 2026 Harshavardhan Sekar. Apache-2.0
#
# Bring the full autonomy stack up on Gazebo (gz-sim) instead of the built-in
# simulator.
#
#   ros2 launch ira_gazebo gazebo.launch.py profile:=cleaning
#   ros2 launch ira_gazebo gazebo.launch.py profile:=agriculture mode:=baseline
#
# What this adds over the built-in path, and nothing else:
#   * gz-sim running the matching world
#   * the robot spawned from the *_gazebo xacro (same kinematics + gz sensors)
#   * ros_gz_bridge mapping gz topics onto the contract in docs/simulators.md
#   * map_prior rasterised from the SDF, because gz does not publish one
#   * gnss_to_odom (agriculture), because gz publishes NavSatFix not Odometry
#
# No autonomy node is configured differently. That is the point.

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)

from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    profile = LaunchConfiguration('profile')
    mode = LaunchConfiguration('mode')
    headless = LaunchConfiguration('headless')
    world_drift = LaunchConfiguration('prior_map_drift')

    gazebo_share = get_package_share_directory('ira_gazebo')

    is_agriculture = PythonExpression(["'", profile, "' == 'agriculture'"])

    world_file = PathJoinSubstitution([
        gazebo_share, 'worlds',
        PythonExpression([
            "'crop_field.sdf' if '", profile, "' == 'agriculture' "
            "else 'warehouse.sdf'",
        ]),
    ])

    urdf_file = PathJoinSubstitution([
        FindPackageShare('ira_gazebo'), 'urdf',
        PythonExpression([
            "'ag_robot_gazebo.urdf.xacro' if '", profile, "' == 'agriculture' "
            "else 'cleaning_robot_gazebo.urdf.xacro'",
        ]),
    ])
    robot_description = ParameterValue(Command(['xacro ', urdf_file]), value_type=str)

    bridge_config = PathJoinSubstitution([
        gazebo_share, 'config',
        PythonExpression([
            "'bridge_agriculture.yaml' if '", profile, "' == 'agriculture' "
            "else 'bridge_cleaning.yaml'",
        ]),
    ])

    # Spawn pose, matching the start pose in the profile's YAML.
    spawn_x = PythonExpression(["'3.0' if '", profile, "' == 'agriculture' else '2.0'"])
    spawn_y = PythonExpression(["'2.6' if '", profile, "' == 'agriculture' else '2.0'"])

    gz_args = PythonExpression([
        "'-r -s ' if '", headless, "'.lower() in ('true','1') else '-r '",
    ])

    return LaunchDescription([
        # Gazebo publishes sim time on /clock; every node must follow it or RViz
        # drops TF ("timestamp earlier than cache") and the RobotModel does not
        # display. Set use_sim_time on all nodes launched below.
        SetParameter(name='use_sim_time', value=True),
        DeclareLaunchArgument(
            'profile', default_value='cleaning',
            choices=['cleaning', 'agriculture'],
            description='Which robot profile and world to bring up.'),
        DeclareLaunchArgument(
            'mode', default_value='adaptive',
            choices=['adaptive', 'baseline'],
            description='adaptive = full system, baseline = ablated comparison.'),
        DeclareLaunchArgument(
            'headless', default_value='false',
            description='Run gz-sim with no GUI (server only).'),
        DeclareLaunchArgument(
            'rviz', default_value='false', description='Start RViz.'),
        DeclareLaunchArgument(
            'record_metrics', default_value='true',
            description='Run the benchmark metrics collector.'),
        DeclareLaunchArgument(
            'prior_map_drift', default_value='0.6',
            description='Fraction of movable models omitted from the prior map.'),
        DeclareLaunchArgument(
            'results_dir', default_value=os.path.join(os.getcwd(), 'results'),
            description='Where the metrics collector writes its output.'),

        # ------------------------------------------------------------ gz-sim
        ExecuteProcess(
            cmd=['ign', 'gazebo', gz_args, world_file],
            output='screen',
            shell=True),

        # -------------------------------------------------------------- spawn
        Node(
            package='ros_gz_sim', executable='create', name='spawn_robot',
            output='screen',
            arguments=[
                '-topic', 'robot_description',
                '-name', 'ira_robot',
                '-x', spawn_x, '-y', spawn_y, '-z', '0.15',
            ]),

        # ------------------------------------------------------------- bridge
        Node(
            package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge',
            output='screen',
            parameters=[{'config_file': bridge_config}]),

        # ----------------------------------------------------------- robot TF
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            name='robot_state_publisher', output='screen',
            parameters=[{'robot_description': robot_description}]),

        # --------------------------------------------------------- map_prior
        # gz-sim has no notion of "the map the robot was given beforehand",
        # so it is rasterised from the SDF here.
        Node(
            package='ira_gazebo', executable='world_to_map.py',
            name='map_prior_publisher', output='screen',
            parameters=[{
                'world_file': world_file,
                'resolution': 0.05,
                'prior_map_drift': ParameterValue(world_drift, value_type=float),
                'seed': 1,
            }]),

        # ------------------------------------------------------- GNSS -> odom
        Node(
            package='ira_localization', executable='gnss_to_odom.py',
            name='gnss_to_odom', output='screen',
            parameters=[{
                'use_first_fix_as_datum': False,
                'datum_latitude': 46.2276,
                'datum_longitude': 2.2137,
                'origin_x': 3.0,
                'origin_y': 2.6,
            }],
            condition=IfCondition(is_agriculture)),

        # ------------------------------------------------- the autonomy stack
        # sim:=gazebo tells it not to start the built-in simulator or its own
        # robot_state_publisher. Nothing else differs.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('ira_bringup'), 'launch', 'autonomy.launch.py',
                ])),
            launch_arguments={
                'profile': profile,
                'mode': mode,
                'sim': 'gazebo',
                'rviz': LaunchConfiguration('rviz'),
                'record_metrics': LaunchConfiguration('record_metrics'),
                'results_dir': LaunchConfiguration('results_dir'),
                'run_label': PythonExpression(["'gazebo_' + '", profile, "'"]),
            }.items()),
    ])
