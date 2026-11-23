import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def evaluate_sim_nodes(context, *args, **kwargs):
    model = context.perform_substitution(LaunchConfiguration('model'))
    wait_for_mission = context.perform_substitution(LaunchConfiguration('wait_for_mission'))
    upright_duration = context.perform_substitution(LaunchConfiguration('upright_duration'))
    transition_duration = context.perform_substitution(LaunchConfiguration('transition_duration'))
    scan_duration = context.perform_substitution(LaunchConfiguration('scan_duration'))
    pitch_sign = context.perform_substitution(LaunchConfiguration('pitch_sign'))
    pitch_total_deg = context.perform_substitution(LaunchConfiguration('pitch_total_deg'))
    keep_tool_yaw = context.perform_substitution(LaunchConfiguration('keep_tool_yaw'))

    pkg_share = get_package_share_directory('mycobot_280_pi_scanner')

    urdf_filename = f'{model}.urdf'
    urdf_path = os.path.join(pkg_share, 'urdf', urdf_filename)
    if not os.path.exists(urdf_path):
        urdf_path = os.path.join(pkg_share, 'urdf', 'mycobot_280_m5.urdf')

    rviz_filename = f'{model}.rviz'
    rviz_path = os.path.join(pkg_share, 'rviz', rviz_filename)
    if not os.path.exists(rviz_path):
        rviz_path = os.path.join(pkg_share, 'rviz', 'mycobot_280_m5.rviz')

    with open(urdf_path, 'r', encoding='utf-8') as f:
        robot_description = f.read()

    nodes = [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='mycobot_280_pi_scanner',
            executable='rviz_scanner_node',
            name='rviz_scanner_node',
            output='screen',
            parameters=[{
                'wait_for_mission': wait_for_mission.lower() == 'true',
                'upright_duration': float(upright_duration),
                'transition_duration': float(transition_duration),
                'scan_duration': float(scan_duration),
                'pitch_sign': float(pitch_sign),
                'pitch_total_deg': float(pitch_total_deg),
                'keep_tool_yaw': keep_tool_yaw.lower() == 'true',
            }],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_path],
        ),
    ]
    return nodes


def generate_launch_description():
    return LaunchDescription([
        # myCobot 280 M5 defaults
        DeclareLaunchArgument('model', default_value='mycobot_280_m5',
                              description='Robot model: mycobot_280_m5 or mycobot_280_pi'),
        DeclareLaunchArgument('wait_for_mission', default_value='true',
                              description='Wait for MQTT INSPECT command before moving'),
        DeclareLaunchArgument('upright_duration', default_value='5.0',
                              description='Upright duration when not waiting for mission (seconds)'),
        DeclareLaunchArgument('transition_duration', default_value='3.0',
                              description='Transition duration to/from scan pose (seconds)'),
        DeclareLaunchArgument('scan_duration', default_value='30.0',
                              description='Scan sweep duration (seconds) - 30 seconds'),
        DeclareLaunchArgument('pitch_sign', default_value='1.0',
                              description='Pitch sign calibration factor'),
        DeclareLaunchArgument('pitch_total_deg', default_value='-45.0',
                              description='Pitch total angle constraint (default -45.0 for forward-angled scan, not too hunched)'),
        DeclareLaunchArgument('keep_tool_yaw', default_value='false',
                              description='Keep end-effector yaw fixed during scan'),

        OpaqueFunction(function=evaluate_sim_nodes),
    ])
