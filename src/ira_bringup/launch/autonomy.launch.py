# Copyright 2026 Harshavardhan Sekar. Apache-2.0
#
# Shared bringup for both profiles.
#
# The single `mode` argument fans out to every adaptive feature in the stack,
# which is what makes the baseline-vs-adaptive benchmark a one-word change:
#
#   mode:=adaptive   full system (health supervision, recovery, slip adaptation)
#   mode:=baseline   classical stack: no health gating, no recovery, no
#                    automatic relocalization -- the comparison point.

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition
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
    use_rviz = LaunchConfiguration('rviz')
    sim = LaunchConfiguration('sim')
    record = LaunchConfiguration('record_metrics')
    results_dir = LaunchConfiguration('results_dir')
    run_label = LaunchConfiguration('run_label')

    bringup_share = get_package_share_directory('ira_bringup')

    # One YAML per profile; the file name is derived from the profile argument.
    params_file = PathJoinSubstitution([
        bringup_share, 'config',
        PythonExpression(["'", profile, "' + '.yaml'"]),
    ])

    # Robot description: cleaning_robot.urdf.xacro or ag_robot.urdf.xacro.
    urdf_file = PathJoinSubstitution([
        FindPackageShare('ira_description'), 'urdf',
        PythonExpression([
            "'cleaning_robot.urdf.xacro' if '", profile,
            "' == 'cleaning' else 'ag_robot.urdf.xacro'",
        ]),
    ])
    robot_description = ParameterValue(
        Command(['xacro ', urdf_file]), value_type=str)

    # ---- the adaptive/baseline switch --------------------------------------
    # Evaluated once at launch time and injected into every node that has an
    # ablation flag, so a benchmark run differs by exactly one argument.
    adaptive = PythonExpression(["'", mode, "' == 'adaptive'"])

    is_agriculture = PythonExpression(["'", profile, "' == 'agriculture'"])
    # An external simulator (Gazebo, CARLA) brings its own sensor source
    # and its own robot_state_publisher, so both are skipped there.
    use_builtin_sim = PythonExpression(["'", sim, "' == 'builtin'"])
    use_slam = LaunchConfiguration('slam')

    ablation = {
        'use_health': ParameterValue(adaptive, value_type=bool),
        'use_health_supervisor': ParameterValue(adaptive, value_type=bool),
        'use_recovery': ParameterValue(adaptive, value_type=bool),
        'use_slip_adaptation': ParameterValue(adaptive, value_type=bool),
        'auto_relocalize': ParameterValue(adaptive, value_type=bool),
        'enforce_health': ParameterValue(adaptive, value_type=bool),
        'use_loop_closure': ParameterValue(adaptive, value_type=bool),
    }

    return LaunchDescription([
        DeclareLaunchArgument(
            'profile', default_value='cleaning',
            choices=['cleaning', 'agriculture'],
            description='Which robot profile to bring up.'),
        DeclareLaunchArgument(
            'mode', default_value='adaptive',
            choices=['adaptive', 'baseline'],
            description='adaptive = full system, baseline = ablated comparison.'),
        DeclareLaunchArgument(
            'sim', default_value='builtin',
            choices=['builtin', 'gazebo', 'carla', 'isaac', 'none'],
            description=(
                'Which simulator feeds the stack. builtin = ira_sim; '
                'gazebo/carla/isaac = an external bridge supplies the sensor '
                'topics; '
                'none = real hardware or a bag.')),
        DeclareLaunchArgument(
            'slam', default_value='true',
            description='Run the pose-graph SLAM back end (ira_slam).'),
        DeclareLaunchArgument(
            'rviz', default_value='false',
            description='Start RViz (needs a display / X forwarding).'),
        DeclareLaunchArgument(
            'record_metrics', default_value='true',
            description='Run the benchmark metrics collector.'),
        DeclareLaunchArgument(
            'results_dir', default_value=os.path.join(os.getcwd(), 'results'),
            description='Where the metrics collector writes CSV/JSON.'),
        DeclareLaunchArgument(
            'run_label', default_value='',
            description='Optional label for the metrics output files.'),
        DeclareLaunchArgument(
            'num_people', default_value='-1',
            description=(
                'Override the wandering-people count from the profile. '
                '0 for a clean coverage run, a higher number to stress the '
                'dynamic-obstacle and recovery behaviour. -1 keeps the profile '
                'default.')),

        GroupAction([
            # ---------------------------------------------------- simulation
            Node(
                package='ira_sim', executable='world_sim_node', name='world_sim',
                output='screen',
                parameters=[
                    params_file,
                    {'num_people_override': LaunchConfiguration('num_people')},
                ],
                condition=IfCondition(use_builtin_sim),
            ),

            # ------------------------------------------------------ robot TF
            Node(
                package='robot_state_publisher', executable='robot_state_publisher',
                name='robot_state_publisher', output='screen',
                parameters=[{'robot_description': robot_description}],
                condition=IfCondition(use_builtin_sim),
            ),

            # ------------------------------------------------------- mapping
            Node(
                package='ira_mapping', executable='lifelong_map_node',
                name='lifelong_map', output='screen',
                parameters=[params_file],
            ),

            # -------------------------------------------------- localization
            Node(
                package='ira_localization', executable='localization_node',
                name='localization', output='screen',
                parameters=[
                    params_file,
                    {
                        'use_slip_adaptation': ablation['use_slip_adaptation'],
                        'auto_relocalize': ablation['auto_relocalize'],
                    },
                ],
            ),
            Node(
                package='ira_localization', executable='localization_health_node',
                name='localization_health', output='screen',
                parameters=[params_file],
            ),

            # ----------------------------------------------- SLAM back end
            # Pose graph: GTSAM iSAM2 when GTSAM was found at build time,
            # the built-in Gauss-Newton optimiser otherwise. Off in baseline
            # mode, so the benchmark measures what it is worth.
            Node(
                package='ira_slam', executable='pose_graph_node',
                name='pose_graph', output='screen',
                parameters=[
                    params_file,
                    {'use_loop_closure': ablation['use_loop_closure']},
                ],
                condition=IfCondition(use_slam),
            ),

            # ------------------------------------------------------ planning
            Node(
                package='ira_planning', executable='local_planner_node',
                name='local_planner', output='screen',
                parameters=[params_file, {'use_health': ablation['use_health']}],
            ),
            Node(
                package='ira_planning', executable='row_navigation_node',
                name='row_navigation', output='screen',
                parameters=[params_file],
                condition=IfCondition(is_agriculture),
            ),

            # ------------------------------------------------------- mission
            Node(
                package='ira_mission', executable='mission_manager_node',
                name='mission_manager', output='screen',
                parameters=[
                    params_file,
                    {
                        'use_health_supervisor': ablation['use_health_supervisor'],
                        'use_recovery': ablation['use_recovery'],
                    },
                ],
            ),
            Node(
                package='ira_mission', executable='safety_monitor_node',
                name='safety_monitor', output='screen',
                parameters=[
                    params_file,
                    {'enforce_health': ablation['enforce_health']},
                ],
            ),

            # ----------------------------------------------------- benchmark
            Node(
                package='ira_benchmark', executable='metrics_collector',
                name='metrics_collector', output='screen',
                parameters=[{
                    'results_dir': results_dir,
                    'profile': profile,
                    'mode': mode,
                    'run_label': run_label,
                }],
                condition=IfCondition(record),
            ),

            # ---------------------------------------------------------- rviz
            Node(
                package='rviz2', executable='rviz2', name='rviz2',
                output='screen',
                arguments=[
                    '-d',
                    PathJoinSubstitution([
                        FindPackageShare('ira_description'), 'rviz', 'autonomy.rviz',
                    ]),
                ],
                condition=IfCondition(use_rviz),
            ),
        ]),
    ])
