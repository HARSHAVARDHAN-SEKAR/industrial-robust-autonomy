# Copyright 2026 Harshavardhan Sekar. Apache-2.0
#
# Run the autonomy stack against CARLA for outdoor perception-degradation
# testing.
#
#   # 1. CARLA server, in its own terminal:
#   ./CarlaUE4.sh -quality-level=Epic
#   # 2. carla_ros_bridge with an ego vehicle, in another:
#   ros2 launch carla_ros_bridge carla_ros_bridge_with_example_ego_vehicle.launch.py
#   # 3. this:
#   ros2 launch ira_carla carla.launch.py weather:=storm_rolls_in
#
# Unlike the Gazebo path this does not spawn the robot: carla_ros_bridge owns
# the ego vehicle. This launch supplies only the adaptation layer and the
# autonomy stack.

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
    mode = LaunchConfiguration('mode')
    weather = LaunchConfiguration('weather')
    role = LaunchConfiguration('role_name')

    carla_params = os.path.join(
        get_package_share_directory('ira_carla'), 'config', 'carla.yaml')

    urdf_file = PathJoinSubstitution([
        FindPackageShare('ira_description'), 'urdf', 'ag_robot.urdf.xacro',
    ])
    robot_description = ParameterValue(Command(['xacro ', urdf_file]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument(
            'mode', default_value='adaptive',
            choices=['adaptive', 'baseline'],
            description='adaptive = full system, baseline = ablated comparison.'),
        DeclareLaunchArgument(
            'weather', default_value='storm_rolls_in',
            choices=['clear', 'storm_rolls_in', 'fog_bank', 'day_to_night',
                     'worst_case'],
            description='Timed weather sequence to play in CARLA.'),
        DeclareLaunchArgument(
            'role_name', default_value='ego_vehicle',
            description='carla_ros_bridge role name of the ego vehicle.'),
        DeclareLaunchArgument(
            'run_weather', default_value='true',
            description='Play the weather scenario (false = leave CARLA alone).'),
        DeclareLaunchArgument(
            'rviz', default_value='false', description='Start RViz.'),
        DeclareLaunchArgument(
            'record_metrics', default_value='true',
            description='Run the benchmark metrics collector.'),
        DeclareLaunchArgument(
            'results_dir', default_value=os.path.join(os.getcwd(), 'results'),
            description='Where the metrics collector writes its output.'),

        # ------------------------------------------- CARLA adaptation layer
        Node(
            package='ira_carla', executable='carla_bridge_node.py',
            name='carla_bridge', output='screen',
            parameters=[carla_params, {'role_name': role}]),

        Node(
            package='ira_localization', executable='gnss_to_odom.py',
            name='gnss_to_odom', output='screen',
            parameters=[carla_params]),

        Node(
            package='ira_carla', executable='weather_scenario.py',
            name='weather_scenario', output='screen',
            parameters=[carla_params, {'scenario': weather}],
            condition=IfCondition(LaunchConfiguration('run_weather'))),

        # ------------------------------------------------------------ robot
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            name='robot_state_publisher', output='screen',
            parameters=[{'robot_description': robot_description}]),

        # ------------------------------------------- the autonomy stack
        # sim:=carla, so the built-in simulator stays off. Every autonomy node
        # is otherwise configured exactly as in the other two simulators.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('ira_bringup'), 'launch', 'autonomy.launch.py',
                ])),
            launch_arguments={
                'profile': 'agriculture',
                'mode': mode,
                'sim': 'carla',
                'rviz': LaunchConfiguration('rviz'),
                'record_metrics': LaunchConfiguration('record_metrics'),
                'results_dir': LaunchConfiguration('results_dir'),
                'run_label': PythonExpression(["'carla_' + '", weather, "'"]),
            }.items()),
    ])
