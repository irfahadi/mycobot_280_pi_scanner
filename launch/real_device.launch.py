import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def evaluate_launch_nodes(context, *args, **kwargs):
    model = context.perform_substitution(LaunchConfiguration('model'))
    port = context.perform_substitution(LaunchConfiguration('port'))
    baud = context.perform_substitution(LaunchConfiguration('baud'))
    speed = context.perform_substitution(LaunchConfiguration('speed'))
    upright_duration = context.perform_substitution(LaunchConfiguration('upright_duration'))
    transition_duration = context.perform_substitution(LaunchConfiguration('transition_duration'))
    scan_duration = context.perform_substitution(LaunchConfiguration('scan_duration'))
    pitch_sign = context.perform_substitution(LaunchConfiguration('pitch_sign'))
    pitch_total_deg = context.perform_substitution(LaunchConfiguration('pitch_total_deg'))
    keep_tool_yaw = context.perform_substitution(LaunchConfiguration('keep_tool_yaw'))
    wait_for_mission = context.perform_substitution(LaunchConfiguration('wait_for_mission'))
    force_sim_joint_states = context.perform_substitution(LaunchConfiguration('force_sim_joint_states'))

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
            executable='device_scanner_node',
            name='device_scanner_node',
            output='screen',
            parameters=[{
                'port': port,
                'baud': int(baud),
                'speed': int(speed),
                'upright_duration': float(upright_duration),
                'transition_duration': float(transition_duration),
                'scan_duration': float(scan_duration),
                'pitch_sign': float(pitch_sign),
                'pitch_total_deg': float(pitch_total_deg),
                'keep_tool_yaw': keep_tool_yaw.lower() == 'true',
                'wait_for_mission': wait_for_mission.lower() == 'true',
                'force_sim_joint_states': force_sim_joint_states.lower() == 'true',
            }],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_path],
            condition=IfCondition(LaunchConfiguration('with_rviz')),
        ),
    ]
    return nodes


def generate_launch_description():
    return LaunchDescription([
        # myCobot 280 M5 defaults: model=mycobot_280_m5, port=/dev/ttyUSB0, baud=115200
        DeclareLaunchArgument('model', default_value='mycobot_280_m5',
                              description='Robot model: mycobot_280_m5 or mycobot_280_pi'),
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB0',
                              description='Serial port (/dev/ttyUSB0 for M5, /dev/ttyAMA0 for Pi)'),
        DeclareLaunchArgument('baud', default_value='115200',
                              description='Serial baud rate (115200 for M5, 1000000 for Pi)'),
        DeclareLaunchArgument('speed', default_value='35',
                              description='Servo motion speed (1-100)'),
        DeclareLaunchArgument('upright_duration', default_value='5.0',
                              description='Duration in upright standby pose (seconds)'),
        DeclareLaunchArgument('transition_duration', default_value='4.0',
                              description='Transition duration to/from scan pose (seconds)'),
        DeclareLaunchArgument('scan_duration', default_value='30.0',
                              description='Scanning sweep duration (seconds) - default 30s'),
        DeclareLaunchArgument('pitch_sign', default_value='1.0',
                              description='Pitch sign calibration factor'),
        DeclareLaunchArgument('pitch_total_deg', default_value='-45.0',
                              description='Pitch total angle constraint (default -45.0 for forward-angled scan, not too hunched)'),
        DeclareLaunchArgument('keep_tool_yaw', default_value='false',
                              description='Keep end-effector yaw fixed during scan'),
        DeclareLaunchArgument('wait_for_mission', default_value='false',
                              description='Wait for MQTT INSPECT mission before moving'),
        DeclareLaunchArgument('force_sim_joint_states', default_value='false',
                              description='Force simulated joint states even if hardware does not respond'),
        DeclareLaunchArgument('with_rviz', default_value='false',
                              description='Launch RViz2 alongside real device node'),

        OpaqueFunction(function=evaluate_launch_nodes),
    ])
