"""Executor sisi myAGV untuk eksperimen: lengan myCobot 280 + gerak lurus basis myAGV.

  # robot nyata (driver myAGV sudah menerbitkan /odom dan menerima /cmd_vel):
  ros2 launch mycobot_280_pi_scanner agv_executor.launch.py
  # uji tanpa robot:
  ros2 launch mycobot_280_pi_scanner agv_executor.launch.py arm_mode:=sim base_mode:=sim
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('mycobot_280_pi_scanner'), 'config', 'agv_executor.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=cfg),
        DeclareLaunchArgument('arm_mode', default_value='real'),
        DeclareLaunchArgument('base_mode', default_value='odom'),
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('baud', default_value='115200'),
        Node(package='mycobot_280_pi_scanner', executable='agv_executor_node', name='agv_executor_node',
             output='screen',
             parameters=[LaunchConfiguration('params_file'),
                         {'arm_mode': LaunchConfiguration('arm_mode'),
                          'base_mode': LaunchConfiguration('base_mode'),
                          'port': LaunchConfiguration('port'),
                          'baud': LaunchConfiguration('baud')}]),
    ])
