"""미션 노드 + 정밀 주차기 + 미션 UI 실행. config/mission.yaml, config/parking.yaml 을 읽는다.

    ros2 launch dd_mission mission.launch.py                 # 미션 노드 + UI (START 를 누르면 시작)
        world 는 실행 중인 Gazebo 에서 자동으로 알아낸다 (world:=auto). bringup 을 먼저 띄워야 한다.
    ros2 launch dd_mission mission.launch.py world:=three_tables   # world 를 직접 지정 (Gazebo 없이 시험할 때 등)
    ros2 launch dd_mission mission.launch.py ui:=false       # UI 없이 (명령은 ros2 service call 로)
    ros2 launch dd_mission mission.launch.py params:=/path/to/my_mission.yaml
    ros2 launch dd_mission mission.launch.py track:=beginner # 정밀 주차 초급 트랙 (정면 근접 정지)
    ros2 launch dd_mission mission.launch.py parking:=false  # 주차기 없이 (미션은 parking_mode:=skip 으로)

실제 차 (robot.launch.py nav:=true map:=<이름> 을 먼저 띄운다):
    ros2 run dd_mission record_table home                    # 차를 그 자리에 세우고 저장. 테이블은 번호 (1, 2, ...)
    ros2 launch dd_mission mission.launch.py world:=real     # 저장한 자리를 돈다. 화면이 없으면 UI 는 자동으로 끈다
    ros2 launch dd_mission mission.launch.py world:=real parking:=false   # 정밀 주차 없이 그 자리에 들르기만
    ros2 run dd_mission mission_ui                           # 노트북에서 UI 만 띄울 때

UI 창을 닫으면 launch 전체가 끝난다. 이때 미션 노드는 진행 중인 Nav2 goal 을 취소하고 종료한다
(로봇이 마지막 goal 을 혼자 계속 따라가지 않게).

UI 없이 명령 (가이드 옵션 B 대신):
    ros2 service call /mission/start  std_srvs/srv/Trigger
    ros2 service call /mission/cancel std_srvs/srv/Trigger
    ros2 service call /mission/home   std_srvs/srv/Trigger
"""
import importlib.util
import os
import re
import subprocess
import time

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# world -> 미션 설정 파일들 (뒤 파일이 앞 파일을 덮어쓴다)
WORLD_PARAMS = {
    'dd_outdoor': ['mission.yaml', 'mission_outdoor.yaml'],
    'three_tables': ['mission.yaml'],
}


def detect_world(timeout=15.0):
    """실행 중인 Gazebo 의 world 이름. 토픽 /world/<이름>/... 에서 읽는다. 반환: 이름 목록 (못 찾으면 빈 목록)."""
    end = time.monotonic() + timeout
    while True:
        try:
            out = subprocess.run(['gz', 'topic', '-l'], capture_output=True, text=True, timeout=5.0).stdout
        except (OSError, subprocess.TimeoutExpired):
            out = ''
        worlds = sorted(set(re.findall(r'^/world/([^/\s]+)/', out, re.M)))
        if worlds or time.monotonic() > end:
            return worlds
        time.sleep(1.0)


def check_tables(path):
    """위치 파일에 방문할 테이블 좌표가 다 있는지. 없으면 mission.yaml 의 시뮬레이션 좌표로 가 버린다."""
    with open(path, encoding='utf-8') as f:
        prm = ((yaml.safe_load(f) or {}).get('mission_action_client') or {}).get('ros__parameters') or {}
    seq = prm.get('sequence') or []
    missing = [k for k in ['home_pose'] + [f'table_{t}' for t in seq] if k not in prm]
    if not seq or missing:
        raise RuntimeError(f'{path}: 방문할 위치가 부족합니다 (sequence={seq}, 없는 값={missing}). '
                           '`ros2 run dd_mission record_table <번호>` 로 저장하세요.')


def mission_files(context):
    """미션 설정 파일 목록, 안내문, 실차인지."""
    cfg = os.path.join(get_package_share_directory('dd_mission'), 'config')
    params = LaunchConfiguration('params').perform(context)
    world = os.path.basename(LaunchConfiguration('world').perform(context))
    world = world[:-4] if world.endswith('.sdf') else world
    if world == 'real':
        tables = params or os.path.expanduser(LaunchConfiguration('tables').perform(context))
        if not os.path.isfile(tables):
            raise RuntimeError(f'저장한 위치가 없습니다: {tables}. 차를 그 자리에 세우고 '
                               '`ros2 run dd_mission record_table home`, `... record_table 1` 로 먼저 저장하세요.')
        check_tables(tables)
        files = [os.path.join(cfg, 'mission.yaml'), os.path.join(cfg, 'mission_real.yaml'), tables]
        return files, f'실제 차 -> 위치 파일: {tables}', True
    if params:
        return [params], f'미션 설정: {params}', False

    choices = ' / '.join(WORLD_PARAMS)
    how = f'world:={world}'
    if world == 'auto':
        found = detect_world()
        if not found:
            raise RuntimeError('실행 중인 Gazebo world 를 찾지 못했습니다. bringup 을 먼저 띄우거나 '
                               f'world:=<{choices} / real> 를 직접 주세요.')
        if len(found) > 1:
            raise RuntimeError(f'Gazebo world 가 여러 개 보입니다 ({", ".join(found)}). '
                               f'world:=<{choices}> 를 직접 주세요.')
        world, how = found[0], f'실행 중인 Gazebo world = {found[0]}'
    if world not in WORLD_PARAMS:
        raise RuntimeError(f'{how}: 이 world 용 미션 설정이 없습니다 (테이블이 없는 world). '
                           f'미션은 {choices} 에서 돌릴 수 있습니다. 다른 설정은 params:=<파일>.')
    return ([os.path.join(cfg, f) for f in WORLD_PARAMS[world]],
            f'{how} -> 미션 설정: {", ".join(WORLD_PARAMS[world])}', False)


def setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)
    files, info, real = mission_files(context)      # 실패하면 노드를 띄우기 전에 launch 가 끝난다
    parking = arg('parking').lower() == 'true'
    override = {'use_sim_time': False} if real else {}
    if real and not parking:
        override['parking_mode'] = 'skip'
    actions = [LogInfo(msg=f'[dd_mission] {info}'),
               Node(package='dd_mission', executable='mission_action_client', name='mission_action_client',
                    output='screen', emulate_tty=True, parameters=files + ([override] if override else []))]
    if parking:
        parking_params = arg('parking_params') or os.path.join(
            get_package_share_directory('dd_mission'), 'config', 'parking_real.yaml' if real else 'parking.yaml')
        actions.append(Node(package='dd_mission', executable='parking_controller', name='parking_controller',
                            output='screen', emulate_tty=True, parameters=[parking_params, {'track': arg('track')}]))
    ui = arg('ui').lower()
    if ui == 'auto':                                # Pi 처럼 화면이나 Qt 가 없으면 끈다
        display = os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')
        ui = 'true' if not real or (display and importlib.util.find_spec('python_qt_binding')) else 'false'
    if ui == 'true':
        actions.append(Node(package='dd_mission', executable='mission_ui', name='mission_ui', output='screen',
                            parameters=[{'use_sim_time': not real}],
                            on_exit=Shutdown(reason='미션 UI 닫힘')))
    else:
        actions.append(LogInfo(msg='[dd_mission] UI 없음. 시작: ros2 service call /mission/start std_srvs/srv/Trigger '
                                   '(또는 노트북에서 ros2 run dd_mission mission_ui)'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='auto',
                              description='테이블 좌표를 고른다: auto (실행 중인 Gazebo 에서 알아냄) | '
                                          'dd_outdoor | three_tables | real (실제 차)'),
        DeclareLaunchArgument('params', default_value='',
                              description='미션 설정 파일을 직접 지정 (world:=real 이면 tables 대신 쓴다)'),
        DeclareLaunchArgument('tables', default_value='~/dd_tables.yaml',
                              description='world:=real 의 위치 파일 (record_table 이 만든다)'),
        DeclareLaunchArgument('parking_params', default_value='',
                              description='비우면 parking.yaml, 실제 차는 parking_real.yaml'),
        DeclareLaunchArgument('ui', default_value='auto', description='Qt 미션 UI: auto | true | false'),
        DeclareLaunchArgument('parking', default_value='true', description='정밀 주차기 (실습 5) 를 띄움'),
        DeclareLaunchArgument('track', default_value='expert', description='주차 트랙: expert | beginner | object (물체 앞) | teach (가르친 자리)'),
        OpaqueFunction(function=setup),
    ])
