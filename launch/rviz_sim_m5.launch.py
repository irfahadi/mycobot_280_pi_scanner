import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Dedicated launch file for Elephant Robotics myCobot 280 M5 RViz2 simulation."""
    pkg_share = get_package_share_directory('mycobot_280_pi_scanner')
    urdf_path = os.path.join(pkg_share, 'urdf', 'mycobot_280_m5.urdf')
    rviz_path = os.path.join(pkg_share, 'rviz', 'mycobot_280_m5.rviz')

    with open(urdf_path, 'r', encoding='utf-8') as f:
        robot_description = f.read()

    return LaunchDescription([
        DeclareLaunchArgument('wait_for_mission', default_value='true',
                              description='Wait for MQTT INSPECT command before moving'),
        DeclareLaunchArgument('upright_duration', default_value='5.0',
                              description='Upright standby duration (seconds)'),
        DeclareLaunchArgument('transition_duration', default_value='3.0',
                              description='Transition duration to/from scan pose (seconds)'),
        DeclareLaunchArgument('scan_duration', default_value='30.0',
                              description='Scan sweep duration (seconds) - 30 seconds'),
        DeclareLaunchArgument('pitch_sign', default_value='1.0',
                              description='Pitch sign calibration factor'),
        DeclareLaunchArgument('keep_tool_yaw', default_value='false',
                              description='Keep end-effector yaw fixed during scan'),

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
                'wait_for_mission': LaunchConfiguration('wait_for_mission'),
                'upright_duration': LaunchConfiguration('upright_duration'),
                'transition_duration': LaunchConfiguration('transition_duration'),
                'scan_duration': LaunchConfiguration('scan_duration'),
                'pitch_sign': LaunchConfiguration('pitch_sign'),
                'keep_tool_yaw': LaunchConfiguration('keep_tool_yaw'),
            }],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_path],
        ),
    ])
