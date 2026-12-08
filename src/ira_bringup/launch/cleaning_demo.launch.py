# Copyright 2026 Harshavardhan Sekar. Apache-2.0
#
# Profile A demo: indoor warehouse cleaning robot.
#
#   ros2 launch ira_bringup cleaning_demo.launch.py mode:=adaptive rviz:=true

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
        DeclareLaunchArgument('run_label', default_value='cleaning',
                              description='Label used in the metrics filenames.'),
        DeclareLaunchArgument('num_people', default_value='-1',
                              description='People to wander the floor; 0 for a '
                                          'clean coverage run. -1 = profile default.'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('ira_bringup'), 'launch', 'autonomy.launch.py',
                ])
            ),
            launch_arguments={
                'profile': 'cleaning',
                'mode': LaunchConfiguration('mode'),
                'rviz': LaunchConfiguration('rviz'),
                'record_metrics': LaunchConfiguration('record_metrics'),
                'run_label': LaunchConfiguration('run_label'),
                'num_people_override': LaunchConfiguration('num_people'),
            }.items(),
        ),
    ])
