"""dd 로봇 한 번에 실행: Gazebo + SLAM + RViz + WASD 조종 창.

world 이름을 보고 실내/실외 설정을 자동으로 고른다.

    ros2 launch dd_bringup bringup.launch.py                         # 실외 마을 (dd_outdoor, 기본)
    ros2 launch dd_bringup bringup.launch.py world:=dd_world.sdf     # 실내
    ros2 launch dd_bringup bringup.launch.py world:=dd_maze.sdf      # 실내 (미로)

직접 준 인자는 자동 설정보다 우선한다. 예) follow:=false

자동주행(go-to-goal) 노드도 함께 띄울 수 있다. 목표는 RViz 의 '2D Goal Pose' 버튼으로 찍는다.
    nav:=topic   : /goal_pose 토픽을 직접 받아 이동 (go_to_goal_topic)
    nav:=action  : /goal_pose -> action client -> action server 로 이동 (feedback/result/cancel)
    nav:=nav2    : Nav2 로 이동. 경로 계획 + 장애물 회피 (SLAM 또는 저장 지도 필요) (기본)
    nav:=none    : 띄우지 않음 (조종만 할 때)

저장한 지도로 주행 (SLAM 대신 map_server + AMCL):
    ros2 launch dd_bringup bringup.launch.py world:=three_tables.sdf map:=three_tables
    map:= 에는 map.yaml 경로, 또는 ~/slam_ws/maps/<이름>/map.yaml 의 <이름> 을 준다.
"""
import os
import shlex
import shutil

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# ---------------------------------------------------------------- 환경별 기본값
# 인자를 주지 않으면(빈 값) world 에 맞는 값이 들어간다.
PRESETS = {
    'indoor': {
        'lidar_max': '30.0',                        # 실내/실외 같은 라이다 (dd.urdf 의 8m 를 바꿔 스폰)
        'slam_config': 'dd_cartographer.lua',       # 실내/실외 공용 (IMU 사용)
        'slam_delay': '5.0',
        'follow': 'false',
    },
    'outdoor': {
        'lidar_max': '30.0',
        'slam_config': 'dd_cartographer.lua',
        'slam_delay': '20.0',                       # 모델이 많아 로딩이 오래 걸림
        'follow': 'true',                           # Gazebo 화면이 로봇 뒤를 따라감
    },
}
OUTDOOR_WORLDS = ('dd_outdoor',)                    # 이름에 이것이 들어가면 실외로 본다
# map:=<이름> 일 때 찾는 폴더 (환경변수 DD_MAPS_DIR 로 바꿀 수 있다)
MAPS_DIR = os.environ.get('DD_MAPS_DIR', os.path.expanduser('~/slam_ws/maps'))


def resolve_map(name):
    """map:= 값을 map.yaml 전체 경로로. 빈 값이면 '' (SLAM 모드)."""
    if not name:
        return ''
    path = os.path.expanduser(name)
    if os.path.isdir(path):
        path = os.path.join(path, 'map.yaml')
    elif not path.endswith('.yaml'):
        path = os.path.join(MAPS_DIR, name, 'map.yaml')
    if not os.path.isfile(path):
        raise RuntimeError(f'지도를 찾지 못했습니다: {path}')
    return os.path.abspath(path)


def include(pkg, file, args):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory(pkg), 'launch', file)),
        launch_arguments=args.items())


def teleop_window():
    """WASD 조종 노드를 새 터미널 창에 띄운다 (키 입력은 터미널이 있어야 받을 수 있다)."""
    if not shutil.which('gnome-terminal'):
        return LogInfo(msg='gnome-terminal 이 없어 조종 창을 띄우지 못했습니다. '
                           '다른 터미널에서: ros2 run dd_teleop wasd_teleop')
    # 새 터미널은 이 launch 의 환경을 물려받지 않으므로 ROS 관련 환경변수를 직접 넘긴다
    keep = ('PATH', 'PYTHONPATH', 'LD_LIBRARY_PATH')
    env = ' '.join(f'{k}={shlex.quote(v)}' for k, v in os.environ.items()
                   if k in keep or k.startswith(('ROS_', 'RMW_', 'AMENT_', 'COLCON_', 'GZ_')))
    script = (f'env {env} ros2 run dd_teleop wasd_teleop --ros-args '
              '-p exit_when_alone:=true || { echo; echo "조종 노드 실행 실패. Enter 를 누르면 닫힙니다."; read; }')
    return ExecuteProcess(
        cmd=['gnome-terminal', '--wait', '--title', 'dd 조종 (WASD)', '--geometry', '62x14',
             '--', 'bash', '-c', script],
        output='log')


def launch_setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    is_true = lambda name: arg(name).lower() == 'true'

    # ---- 1) world 로 실내/실외를 정하고, 비어 있는 인자를 채운다 ----
    world = arg('world')
    env = 'outdoor' if any(w in os.path.basename(world) for w in OUTDOOR_WORLDS) else 'indoor'
    cfg = {k: (arg(k) or v) for k, v in PRESETS[env].items()}
    actions = [LogInfo(msg=f'[dd_bringup] world={world} -> {env} 설정: ' +
                       ', '.join(f'{k}={v}' for k, v in cfg.items()))]

    # ---- 2) Gazebo + 로봇 + bridge (RViz 는 아래에서 하나만 띄움) ----
    actions.append(include('dd_gazebo', 'sim.launch.py', {
        'world': world,
        'gz_args': arg('gz_args'),
        'x': arg('x'), 'y': arg('y'), 'yaw': arg('yaw'),
        'follow': cfg['follow'],
        'lidar_max': cfg['lidar_max'],
        'rviz': 'false',
    }))

    # ---- 3) 위치 추정: SLAM(지도를 만들며) 또는 저장 지도 + AMCL ----
    map_yaml = resolve_map(arg('map'))
    slam_rviz = os.path.join(get_package_share_directory('dd_slam'), 'rviz', 'slam.rviz')
    has_map = bool(map_yaml) or is_true('slam')    # map 프레임이 생기는가
    delay = float(cfg['slam_delay'])               # Gazebo 가 /clock, /scan 을 내보낼 때까지
    if map_yaml:
        actions.append(LogInfo(msg=f'[dd_bringup] 저장 지도 모드: {map_yaml} (SLAM 끔, AMCL 사용)'))
        actions.append(TimerAction(period=delay, actions=[
            include('dd_nav2', 'localization.launch.py',
                    {'map': map_yaml, 'x': arg('x'), 'y': arg('y'), 'yaw': arg('yaw')})]))
        if is_true('rviz'):
            actions.append(Node(package='rviz2', executable='rviz2', arguments=['-d', slam_rviz],
                                parameters=[{'use_sim_time': True}]))
    elif is_true('slam'):
        actions.append(TimerAction(period=delay, actions=[
            include('dd_slam', 'slam.launch.py',
                    {'rviz': arg('rviz'), 'config': cfg['slam_config']})]))
    elif is_true('rviz'):
        # 지도 없이 실행할 때는 시뮬레이션용 RViz (odom 기준)
        actions.append(Node(
            package='rviz2', executable='rviz2',
            arguments=['-d', os.path.join(
                get_package_share_directory('dd_gazebo'), 'rviz', 'sim.rviz')],
            parameters=[{'use_sim_time': True}]))

    # ---- 4) 자동주행 노드 ----
    nav = arg('nav').lower()
    if nav not in ('none', 'topic', 'action', 'nav2'):
        raise RuntimeError(f"nav:={nav} 는 지원하지 않습니다. none / topic / action / nav2 중 하나")
    if nav == 'nav2':
        if not has_map:
            raise RuntimeError('nav:=nav2 (기본) 는 지도가 필요합니다. slam:=true 이거나 map:=<지도> 를 주세요. '
                               '지도 없이 띄우려면 nav:=none / topic / action.')
        # /map 과 map->odom TF 가 생긴 뒤에 시작
        actions.append(TimerAction(period=delay + 5.0,
                                   actions=[include('dd_nav2', 'nav2.launch.py', {})]))
    elif nav != 'none':
        nav_params = [{
            'use_sim_time': True,
            # SLAM 이 있으면 map 기준(RViz 도 map 기준), 없으면 odom 기준
            'global_frame': 'map' if has_map else 'odom',
            'max_linear': float(arg('nav_speed')),
        }]
        if nav == 'topic':
            nodes = [Node(package='dd_navigation', executable='go_to_goal_topic',
                          parameters=nav_params, output='screen')]
        else:
            nodes = [
                Node(package='dd_navigation', executable='go_to_goal_action_server',
                     parameters=nav_params + [{'timeout_sec': 300.0}], output='screen'),
                # 인자 없이 실행 = RViz 연동 모드: /goal_pose 를 action goal 로 바꿔 보낸다
                Node(package='dd_navigation', executable='go_to_goal_action_client',
                     parameters=[{'use_sim_time': True}], output='screen'),
            ]
        actions.append(TimerAction(period=delay + 3.0, actions=nodes))   # map TF 가 생긴 뒤
    if nav != 'none':
        actions.append(LogInfo(msg=f"[dd_bringup] 자동주행 nav:={nav}. RViz 위쪽 '2D Goal Pose' 를 누르고 "
                                   '지도 위를 클릭(드래그로 방향)하면 그곳으로 갑니다.'))

    # ---- 5) WASD 조종 창 ----
    if is_true('teleop'):
        actions.append(teleop_window())
    return actions


def generate_launch_description():
    auto = '(비우면 world 에 맞게 자동)'
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='dd_outdoor.sdf',
                              description='dd_outdoor.sdf / dd_world.sdf / dd_maze.sdf / three_tables.sdf 또는 전체 경로'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('slam', default_value='true', description='Cartographer 실행 여부'),
        DeclareLaunchArgument('map', default_value='',
                              description='저장 지도로 주행: map.yaml 경로 또는 ~/slam_ws/maps 안의 이름 (주면 SLAM 대신 AMCL)'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('teleop', default_value='true',
                              description='WASD 조종 창을 새 터미널로 띄움'),
        DeclareLaunchArgument('nav', default_value='nav2',
                              description='자동주행: none / topic / action / nav2'),
        DeclareLaunchArgument('nav_speed', default_value='0.5',
                              description='topic/action 방식 최고 속도(m/s). nav2 는 dd_nav2 설정 파일에서'),
        DeclareLaunchArgument('gz_args', default_value='-r',
                              description='"-r -s" = Gazebo GUI 없이'),
        # 아래 4개는 world 에 따라 자동으로 정해진다 (PRESETS 참고)
        DeclareLaunchArgument('lidar_max', default_value='',
                              description=f'라이다 최대 거리(m) {auto}'),
        DeclareLaunchArgument('slam_config', default_value='',
                              description=f'Cartographer 설정 파일 {auto}'),
        DeclareLaunchArgument('slam_delay', default_value='',
                              description=f'SLAM 시작 대기(초) {auto}'),
        DeclareLaunchArgument('follow', default_value='',
                              description=f'Gazebo 화면이 로봇을 따라감 {auto}'),
        OpaqueFunction(function=launch_setup),
    ])
