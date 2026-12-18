"""실차 하드웨어 드라이버 실행: ESP32 베이스(GPIO UART) + LD19 라이다(USB).

    ros2 launch dd_base base.launch.py
    ros2 launch dd_base base.launch.py lidar_port:=/dev/ttyUSB0      # udev 규칙 설치 전
    ros2 launch dd_base base.launch.py lidar:=false                   # 베이스만
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory('dd_base'), 'config', 'base.yaml')
    cfg = LaunchConfiguration('params')
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=params),
        DeclareLaunchArgument('port', default_value='/dev/ttyAMA0', description='ESP32 HAT 시리얼'),
        DeclareLaunchArgument('lidar', default_value='true'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/dd_lidar', description='라이다 USB 시리얼'),
        Node(package='dd_base', executable='base_driver', name='base_driver', output='screen',
             parameters=[cfg, {'port': LaunchConfiguration('port')}]),
        Node(package='dd_base', executable='ld_lidar', name='ld_lidar', output='screen',
             parameters=[cfg, {'port': LaunchConfiguration('lidar_port')}],
             condition=IfCondition(LaunchConfiguration('lidar'))),
    ])
