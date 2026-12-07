# Copyright 2026 Harshavardhan Sekar. Apache-2.0
#
# Profile B demo: outdoor crop-row agricultural robot.
#
#   ros2 launch ira_bringup agriculture_demo.launch.py mode:=adaptive rviz:=true

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='adaptive',
                              choices=['adaptive', 'baseline'],
                              description='adaptive = full system, baseline = ablated.'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Start RViz.'),
        DeclareLaunchArgument('record_metrics', default_value='true',
                              description='Record benchmark metrics.'),
        DeclareLaunchArgument('num_people', default_value='-1',
                              description='People/obstacles to wander the field; '
                                          '0 for a clean run. -1 = profile default.'),
        DeclareLaunchArgument('run_label', default_value='agriculture',
                              description='Label used in the metrics filenames.'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('ira_bringup'), 'launch', 'autonomy.launch.py',
                ])
            ),
            launch_arguments={
                'profile': 'agriculture',
                'mode': LaunchConfiguration('mode'),
                'rviz': LaunchConfiguration('rviz'),
                'record_metrics': LaunchConfiguration('record_metrics'),
                'run_label': LaunchConfiguration('run_label'),
                'num_people': LaunchConfiguration('num_people'),
            }.items(),
        ),
    ])
