"""실차 dd 로봇 실행 (Raspberry Pi 4 에서): 하드웨어 드라이버 + 로봇 모델 + SLAM / Nav2.

Gazebo 대신 dd_base 가 /cmd_vel, /odom, /imu/data, /scan 을 맡는다. 시간은 실제 시계 (use_sim_time=false).

    ros2 launch dd_bringup robot.launch.py                 # 하드웨어 + Cartographer SLAM
    ros2 launch dd_bringup robot.launch.py slam:=false     # 하드웨어 + 로봇 모델만 (센서 / 보정 확인)
    ros2 launch dd_bringup robot.launch.py nav:=true       # SLAM + Nav2 (지도를 만들면서 자율주행)
    ros2 launch dd_bringup robot.launch.py nav:=true map:=<이름>     # 저장 지도 + AMCL + Nav2

목표는 노트북 RViz 의 '2D Goal Pose' 로 찍는다. 자율주행 중 wasd_teleop 을 누르면 명령이 섞이므로 급할 때만 쓴다.

RViz 와 조종은 같은 네트워크의 노트북에서 (Pi 와 노트북의 ROS_DOMAIN_ID 를 같게):
    rviz2 -d $(ros2 pkg prefix dd_slam)/share/dd_slam/rviz/slam.rviz
    ros2 run dd_teleop wasd_teleop --ros-args -p real:=true

지도 저장 (Pi 또는 노트북에서):
    ros2 launch dd_bringup save_map.launch.py name:=<이름>      # -> ~/DD_SLAM/maps/<이름>/map.yaml
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def include(pkg, file, args):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory(pkg), 'launch', file)),
        launch_arguments=args.items())


def maps_dir():
    """지도 폴더: DD_MAPS_DIR, 없으면 ~/DD_SLAM/maps, 그것도 없으면 ~/slam_ws/maps."""
    if os.environ.get('DD_MAPS_DIR'):
        return os.path.expanduser(os.environ['DD_MAPS_DIR'])
    pi = os.path.expanduser('~/DD_SLAM/maps')
    return pi if os.path.isdir(pi) else os.path.expanduser('~/slam_ws/maps')


def resolve_map(name):
    """map:= 값 (이름 또는 map.yaml 경로) -> 전체 경로. 빈 값이면 '' (SLAM)."""
    if not name:
        return ''
    path = os.path.expanduser(name) if name.endswith('.yaml') else os.path.join(maps_dir(), name, 'map.yaml')
    if not os.path.isfile(path):
        raise RuntimeError(f'지도를 찾지 못했습니다: {path}')
    return os.path.abspath(path)


def setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)
    is_true = lambda n: arg(n).lower() == 'true'
    nav = {'true': 'nav2', 'false': 'none'}.get(arg('nav').lower(), arg('nav').lower())
    if nav not in ('nav2', 'topic', 'action', 'none'):
        raise RuntimeError(f"nav:={arg('nav')} 는 지원하지 않습니다. true(nav2) / false / topic / action 중 하나")
    map_yaml = resolve_map(arg('map'))
    has_map = bool(map_yaml) or is_true('slam')
    if nav == 'nav2' and not has_map:
        raise RuntimeError('nav:=true 는 지도가 필요합니다. slam:=true 이거나 map:=<지도> 를 주세요.')
    urdf = os.path.join(get_package_share_directory('dd_description'), 'urdf', 'dd_real.urdf')
    with open(urdf, encoding='utf-8') as f:
        robot_desc = f.read()
    actions = []

    # 1) 하드웨어: ESP32 HAT (모터, 엔코더, IMU, OLED) + 라이다
    if is_true('hardware'):
        actions.append(include('dd_base', 'base.launch.py', {'port': arg('port'), 'lidar_port': arg('lidar_port')}))

    # 2) 로봇 모델: base_footprint -> base_link -> laser_link 고정 TF (치수는 dd_real.urdf)
    actions.append(Node(package='robot_state_publisher', executable='robot_state_publisher',
                        parameters=[{'robot_description': robot_desc, 'use_sim_time': False}], output='screen'))
    # 바퀴 joint 는 TF 에만 쓰이므로 0 으로 발행 (RViz 에서 바퀴가 보이게)
    actions.append(Node(package='joint_state_publisher', executable='joint_state_publisher',
                        parameters=[{'use_sim_time': False}], output='log'))

    # 3) 위치 추정: 저장 지도 + AMCL, 또는 SLAM. 센서가 올라온 뒤 시작
    nav_params = os.path.join(get_package_share_directory('dd_nav2'), 'config', 'dd_nav2_params_real.yaml')
    if map_yaml:
        where = include('dd_nav2', 'localization.launch.py', {
            'use_sim_time': 'false', 'params_file': nav_params, 'map': map_yaml,
            'x': arg('x'), 'y': arg('y'), 'yaw': arg('yaw')})
        actions.append(LogInfo(msg=f'[dd_bringup] 저장 지도 모드: {map_yaml}'))
    else:
        where = include('dd_slam', 'slam.launch.py', {
            'use_sim_time': 'false', 'rviz': arg('rviz'), 'config': arg('slam_config')})
    if has_map:
        actions.append(TimerAction(period=float(arg('slam_delay')), actions=[where]))

    # 4) 자율주행: 지도와 map->odom TF 가 나온 뒤 시작
    delay = float(arg('nav_delay'))
    if nav == 'nav2':
        actions.append(TimerAction(period=delay, actions=[
            include('dd_nav2', 'nav2.launch.py', {'use_sim_time': 'false', 'params_file': nav_params})]))
    elif nav in ('topic', 'action'):
        # 목표로 곧장 간다. 장애물을 돌아가지 못하고 앞이 막히면 멈춰서 기다린다
        params = {'use_sim_time': False, 'global_frame': 'map' if has_map else 'odom',
                  'max_linear': 0.10, 'max_angular': 0.7, 'stop_distance': 0.12}
        if nav == 'topic':
            nodes = [Node(package='dd_navigation', executable='go_to_goal_topic', parameters=[params], output='screen')]
        else:
            nodes = [Node(package='dd_navigation', executable='go_to_goal_action_server',
                          parameters=[params, {'timeout_sec': 300.0}], output='screen'),
                     Node(package='dd_navigation', executable='go_to_goal_action_client',
                          parameters=[{'use_sim_time': False}], output='screen')]
        actions.append(TimerAction(period=delay, actions=nodes))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/serial0', description='ESP32 HAT 시리얼'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/dd_lidar', description='라이다 USB 시리얼'),
        DeclareLaunchArgument('hardware', default_value='true', description='false 면 드라이버 없이 (PC 시험용)'),
        DeclareLaunchArgument('slam', default_value='true'),
        DeclareLaunchArgument('slam_config', default_value='dd_cartographer_real.lua'),
        DeclareLaunchArgument('slam_delay', default_value='3.0', description='센서가 뜰 때까지 대기(초)'),
        DeclareLaunchArgument('rviz', default_value='false', description='Pi 에 모니터가 없으므로 기본 끔'),
        DeclareLaunchArgument('nav', default_value='false',
                              description='true (Nav2) / false / topic / action (장애물을 돌아가지 못함)'),
        DeclareLaunchArgument('nav_delay', default_value='8.0', description='SLAM / AMCL 이 뜰 때까지 대기(초)'),
        DeclareLaunchArgument('map', default_value='', description='저장 지도 이름 또는 map.yaml 경로. 비우면 SLAM'),
        DeclareLaunchArgument('x', default_value='0.0', description='저장 지도에서 시작 위치 (m)'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='rad'),
        OpaqueFunction(function=setup),
    ])
