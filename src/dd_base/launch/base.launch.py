"""실차 하드웨어 드라이버 실행: ESP32 베이스(GPIO UART) + 라이다(USB, YDLIDAR G4 또는 LD19).

    ros2 launch dd_base base.launch.py
    ros2 launch dd_base base.launch.py lidar_port:=/dev/ttyUSB0      # udev 규칙 설치 전
    ros2 launch dd_base base.launch.py lidar_model:=ld19              # 예전 라이다
    ros2 launch dd_base base.launch.py lidar:=false                   # 베이스만
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory('dd_base'), 'config', 'base.yaml')
    cfg = LaunchConfiguration('params')
    driver = PythonExpression(["{'g4': 'yd_lidar', 'ld19': 'ld_lidar'}['", LaunchConfiguration('lidar_model'), "']"])
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=params),
        DeclareLaunchArgument('port', default_value='/dev/serial0', description='ESP32 HAT 시리얼'),
        DeclareLaunchArgument('lidar', default_value='true'),
        DeclareLaunchArgument('lidar_model', default_value='g4', choices=['g4', 'ld19']),
        DeclareLaunchArgument('lidar_port', default_value='/dev/dd_lidar', description='라이다 USB 시리얼'),
        Node(package='dd_base', executable='base_driver', name='base_driver', output='screen',
             parameters=[cfg, {'port': LaunchConfiguration('port')}]),
        Node(package='dd_base', executable=driver, name=driver, output='screen',
             parameters=[cfg, {'port': LaunchConfiguration('lidar_port')}],
             condition=IfCondition(LaunchConfiguration('lidar'))),
    ])
