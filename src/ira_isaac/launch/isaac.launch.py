# Copyright 2026 Harshavardhan Sekar. Apache-2.0
#
# ROS-side bringup for the Isaac Sim path.
#
# Isaac Sim runs as a separate application under its own Python, so this is a
# two-terminal workflow:
#
#   # terminal 1 -- Isaac Sim (needs an RTX GPU, NOT in the container)
#   ~/isaacsim/python.sh src/ira_isaac/scripts/isaac_sim_app.py \
#       --profile cleaning
#
#   # terminal 2 -- this
#   ros2 launch ira_isaac isaac.launch.py profile:=cleaning
#
# What this supplies that Isaac does not:
#   isaac_bridge         /ground_truth, /odom with wheel error, its TF, /gnss/fix
#   gnss_to_odom         /gnss/fix -> /gnss/odom      (agriculture only)
#   map_prior_publisher  the latched /map_prior, rasterised from the SDF
#
# Then the unmodified autonomy stack, with sim:=isaac so the built-in
# simulator stays off.

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    profile = LaunchConfiguration('profile')
    mode = LaunchConfiguration('mode')

    isaac_share = get_package_share_directory('ira_isaac')

    is_agriculture = PythonExpression(["'", profile, "' == 'agriculture'"])

    params_file = PathJoinSubstitution([
        isaac_share, 'config',
        PythonExpression([
            "'isaac_agriculture.yaml' if '", profile, "' == 'agriculture' "
            "else 'isaac.yaml'",
        ]),
    ])

    # The occupancy prior is rasterised from the SAME SDF the USD stage was
    # converted from, so the map and the scene cannot disagree.
    world_sdf = PathJoinSubstitution([
        FindPackageShare('ira_gazebo'), 'worlds',
        PythonExpression([
            "'crop_field.sdf' if '", profile, "' == 'agriculture' "
            "else 'warehouse.sdf'",
        ]),
    ])

    urdf_file = PathJoinSubstitution([
        FindPackageShare('ira_description'), 'urdf',
        PythonExpression([
            "'ag_robot.urdf.xacro' if '", profile, "' == 'agriculture' "
            "else 'cleaning_robot.urdf.xacro'",
        ]),
    ])
    robot_description = ParameterValue(Command(['xacro ', urdf_file]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument(
            'profile', default_value='cleaning',
            choices=['cleaning', 'agriculture'],
            description='Must match the --profile given to isaac_sim_app.py.'),
        DeclareLaunchArgument(
            'mode', default_value='adaptive',
            choices=['adaptive', 'baseline'],
            description='adaptive = full system, baseline = ablated comparison.'),
        DeclareLaunchArgument(
            'rviz', default_value='false', description='Start RViz.'),
        DeclareLaunchArgument(
            'record_metrics', default_value='true',
            description='Run the benchmark metrics collector.'),
        DeclareLaunchArgument(
            'results_dir', default_value=os.path.join(os.getcwd(), 'results'),
            description='Where the metrics collector writes its output.'),

        # ---------------------------------------- Isaac adaptation layer
        Node(
            package='ira_isaac', executable='isaac_bridge.py',
            name='isaac_bridge', output='screen',
            parameters=[params_file]),

        Node(
            package='ira_localization', executable='gnss_to_odom.py',
            name='gnss_to_odom', output='screen',
            parameters=[params_file],
            condition=IfCondition(is_agriculture)),

        Node(
            package='ira_gazebo', executable='world_to_map.py',
            name='map_prior_publisher', output='screen',
            parameters=[params_file, {'world_file': world_sdf}]),

        # --------------------------------------------------------- robot TF
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            name='robot_state_publisher', output='screen',
            parameters=[{'robot_description': robot_description}]),

        # ------------------------------------------------- the autonomy stack
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('ira_bringup'), 'launch', 'autonomy.launch.py',
                ])),
            launch_arguments={
                'profile': profile,
                'mode': mode,
                'sim': 'isaac',
                'rviz': LaunchConfiguration('rviz'),
                'record_metrics': LaunchConfiguration('record_metrics'),
                'results_dir': LaunchConfiguration('results_dir'),
                'run_label': PythonExpression(["'isaac_' + '", profile, "'"]),
            }.items()),
    ])
