"""실차 dd 로봇 실행 (Raspberry Pi 4 에서): 하드웨어 드라이버 + 로봇 모델 + SLAM / Nav2.

Gazebo 대신 dd_base 가 /cmd_vel, /odom, /imu/data, /scan 을 맡는다. 시간은 실제 시계 (use_sim_time=false).

    ros2 launch dd_bringup robot.launch.py                 # 하드웨어 + Cartographer SLAM
    ros2 launch dd_bringup robot.launch.py slam:=false     # 하드웨어 + 로봇 모델만 (센서 / 보정 확인)
    ros2 launch dd_bringup robot.launch.py nav:=true       # SLAM + Nav2 (지도를 만들면서 자율주행)
    ros2 launch dd_bringup robot.launch.py nav:=true map:=<이름>     # 저장 지도에서 자율주행 + 새로운 곳은 이어 그리기
    ros2 launch dd_bringup robot.launch.py nav:=true map:=<이름> update:=false     # 지도를 고정하고 AMCL 로 위치만

진입 금지 / 감속 구역: map:= 으로 켤 때 <지도 폴더>/<이름>/zones.yaml 을 자동으로 적용 (zones:=false 로 끔).
    ros2 run dd_navigation zones <이름> draw     # RViz 'Publish Point' 로 구역 그리기

이어 그리기는 <지도 폴더>/<이름>/map.pbstream (save_map.launch.py 가 함께 저장) 이 있어야 한다. 없으면 AMCL 로 돈다.
늘어난 지도는 저절로 저장되지 않는다. 끄기 전에 save_map.launch.py name:=<이름> overwrite:=true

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


def zone_params(nav_params, map_yaml):
    """zones.yaml 로 마스크를 다시 만들고, costmap 필터를 켠 Nav2 설정 파일을 만든다.
    zones.yaml 이 없어도 빈 마스크로 켠다 (자율주행 중 zones draw 로 그린 구역이 바로 반영되게).
    돌려주는 값: (Nav2 설정 파일, {'keepout': 마스크, 'speed': 마스크})."""
    import yaml
    from dd_navigation import zones
    d = os.path.dirname(map_yaml)
    masks = zones.build(d, quiet=True)
    with open(nav_params, encoding='utf-8') as fp:
        p = yaml.safe_load(fp)
    keepout = {'plugin': 'nav2_costmap_2d::KeepoutFilter', 'enabled': True,
               'filter_info_topic': '/costmap_filter_info'}
    speed = {'plugin': 'nav2_costmap_2d::SpeedFilter', 'enabled': True,
             'filter_info_topic': '/speed_filter_info', 'speed_limit_topic': '/speed_limit'}
    g = p['global_costmap']['global_costmap']['ros__parameters']
    g.update({'filters': ['keepout_filter', 'speed_filter'], 'keepout_filter': keepout, 'speed_filter': speed})
    loc = p['local_costmap']['local_costmap']['ros__parameters']   # 가까운 곳 회피도 금지 구역을 피하게
    loc.update({'filters': ['keepout_filter'], 'keepout_filter': dict(keepout)})   # 같은 dict 를 두 번 쓰면 yaml 별칭(&id) 이 생겨 ROS 가 못 읽음
    p['controller_server']['ros__parameters']['speed_limit_topic'] = '/speed_limit'
    out = os.path.expanduser('~/.ros/dd_nav2_params_zones.yaml')
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, 'w', encoding='utf-8') as fp:
        fp.write(f'# robot.launch.py 가 {nav_params} 에 구역 필터를 더해 자동 생성. 직접 고치지 말 것\n')
        yaml.safe_dump(p, fp, allow_unicode=True, sort_keys=False)
    return out, masks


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
        actions.append(include('dd_base', 'base.launch.py', {
            'port': arg('port'), 'lidar_port': arg('lidar_port'), 'lidar_model': arg('lidar_model')}))

    # 2) 로봇 모델: base_footprint -> base_link -> laser_link 고정 TF (치수는 dd_real.urdf)
    actions.append(Node(package='robot_state_publisher', executable='robot_state_publisher',
                        parameters=[{'robot_description': robot_desc, 'use_sim_time': False}], output='screen'))
    # 바퀴 joint 는 TF 에만 쓰이므로 0 으로 발행 (RViz 에서 바퀴가 보이게)
    actions.append(Node(package='joint_state_publisher', executable='joint_state_publisher',
                        parameters=[{'use_sim_time': False}], output='log'))

    # 3) 위치 추정: 저장 지도 + AMCL, 또는 SLAM. 센서가 올라온 뒤 시작
    nav_params = os.path.join(get_package_share_directory('dd_nav2'), 'config', 'dd_nav2_params_real.yaml')
    state = os.path.join(os.path.dirname(map_yaml), 'map.pbstream') if map_yaml else ''
    if map_yaml and is_true('update') and os.path.isfile(state):
        where = include('dd_slam', 'slam.launch.py', {
            'use_sim_time': 'false', 'rviz': arg('rviz'), 'config': arg('slam_config'), 'load_state': state,
            'x': arg('x'), 'y': arg('y'), 'yaw': arg('yaw')})
        actions.append(LogInfo(msg=f'[dd_bringup] 저장 지도에 이어 그리기: {state}'))
    elif map_yaml:
        if is_true('update'):
            actions.append(LogInfo(msg=f'[dd_bringup] {state} 가 없어 지도를 갱신하지 않습니다 (고정 지도)'))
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
        masks = None
        if map_yaml and is_true('zones'):
            nav_params, masks = zone_params(nav_params, map_yaml)
        if masks:
            # 마스크 서버를 Nav2 보다 먼저 띄워, costmap 이 처음부터 구역을 받게 한다
            actions.append(TimerAction(period=max(0.0, delay - 4.0), actions=[
                include('dd_nav2', 'zones.launch.py', {'use_sim_time': 'false', 'keepout_mask': masks['keepout'],
                                                       'speed_mask': masks['speed']})]))
            actions.append(LogInfo(msg=f'[dd_bringup] 진입 금지 / 감속 구역 적용: {os.path.dirname(map_yaml)}/zones.yaml'))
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
        DeclareLaunchArgument('lidar_model', default_value='g4', description='g4 (YDLIDAR G4) / ld19'),
        DeclareLaunchArgument('hardware', default_value='true', description='false 면 드라이버 없이 (PC 시험용)'),
        DeclareLaunchArgument('slam', default_value='true'),
        DeclareLaunchArgument('slam_config', default_value='dd_cartographer_real.lua'),
        DeclareLaunchArgument('slam_delay', default_value='3.0', description='센서가 뜰 때까지 대기(초)'),
        DeclareLaunchArgument('rviz', default_value='false', description='Pi 에 모니터가 없으므로 기본 끔'),
        DeclareLaunchArgument('nav', default_value='false',
                              description='true (Nav2) / false / topic / action (장애물을 돌아가지 못함)'),
        DeclareLaunchArgument('nav_delay', default_value='8.0', description='SLAM / AMCL 이 뜰 때까지 대기(초)'),
        DeclareLaunchArgument('map', default_value='', description='저장 지도 이름 또는 map.yaml 경로. 비우면 SLAM'),
        DeclareLaunchArgument('update', default_value='true', description='map:= 일 때 새로운 곳을 이어 그린다'),
        DeclareLaunchArgument('zones', default_value='true',
                              description='map:= 의 zones.yaml (진입 금지 / 감속 구역) 을 적용'),
        DeclareLaunchArgument('x', default_value='0.0', description='저장 지도에서 시작 위치 (m)'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='rad'),
        OpaqueFunction(function=setup),
    ])
