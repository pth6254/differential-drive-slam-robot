"""실차 dd 로봇 실행 (Raspberry Pi 4 에서): 하드웨어 드라이버 + 로봇 모델 + SLAM.

Gazebo 대신 dd_base 가 /cmd_vel, /odom, /imu/data, /scan 을 맡는다. 시간은 실제 시계 (use_sim_time=false).

    ros2 launch dd_bringup robot.launch.py                 # 하드웨어 + Cartographer SLAM
    ros2 launch dd_bringup robot.launch.py slam:=false     # 하드웨어 + 로봇 모델만 (센서 / 보정 확인)

RViz 와 조종은 같은 네트워크의 노트북에서 (Pi 와 노트북의 ROS_DOMAIN_ID 를 같게):
    rviz2 -d $(ros2 pkg prefix dd_slam)/share/dd_slam/rviz/slam.rviz
    ros2 run dd_teleop wasd_teleop

지도 저장 (Pi 또는 노트북에서):
    ros2 run nav2_map_server map_saver_cli -f ~/slam_ws/maps/<이름>/map
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def include(pkg, file, args):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory(pkg), 'launch', file)),
        launch_arguments=args.items())


def generate_launch_description():
    urdf = os.path.join(get_package_share_directory('dd_description'), 'urdf', 'dd.urdf')
    with open(urdf, encoding='utf-8') as f:
        robot_desc = f.read()
    arg = LaunchConfiguration

    # 1) 하드웨어: ESP32 HAT (모터, 엔코더, IMU, OLED) + 라이다
    hardware = include('dd_base', 'base.launch.py', {
        'port': arg('port'), 'lidar_port': arg('lidar_port')})

    # 2) 로봇 모델: base_footprint -> base_link -> laser_link 고정 TF (치수는 dd.urdf)
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': robot_desc, 'use_sim_time': False}],
               output='screen')
    # 바퀴 joint 는 TF 에만 쓰이므로 0 으로 발행 (RViz 에서 바퀴가 보이게)
    jsp = Node(package='joint_state_publisher', executable='joint_state_publisher',
               parameters=[{'use_sim_time': False}], output='log')

    # 3) SLAM: 센서가 올라온 뒤 시작. RViz 는 노트북에서 띄우므로 기본 끔
    slam = TimerAction(period=arg('slam_delay'), actions=[
        include('dd_slam', 'slam.launch.py', {
            'use_sim_time': 'false', 'rviz': arg('rviz'), 'config': arg('slam_config')})],
        condition=IfCondition(arg('slam')))

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyAMA0', description='ESP32 HAT 시리얼'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/dd_lidar', description='라이다 USB 시리얼'),
        DeclareLaunchArgument('slam', default_value='true'),
        DeclareLaunchArgument('slam_config', default_value='dd_cartographer_real.lua'),
        DeclareLaunchArgument('slam_delay', default_value='3.0', description='센서가 뜰 때까지 대기(초)'),
        DeclareLaunchArgument('rviz', default_value='false', description='Pi 에 모니터가 없으므로 기본 끔'),
        hardware, rsp, jsp, slam,
    ])
