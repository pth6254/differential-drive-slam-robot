"""미션 노드 + 정밀 주차기 + 미션 UI 실행. config/mission.yaml, config/parking.yaml 을 읽는다.

    ros2 launch dd_mission mission.launch.py                 # 미션 노드 + UI (START 를 누르면 시작)
        world 는 실행 중인 Gazebo 에서 자동으로 알아낸다 (world:=auto). bringup 을 먼저 띄워야 한다.
    ros2 launch dd_mission mission.launch.py world:=three_tables   # world 를 직접 지정 (Gazebo 없이 시험할 때 등)
    ros2 launch dd_mission mission.launch.py ui:=false       # UI 없이 (명령은 ros2 service call 로)
    ros2 launch dd_mission mission.launch.py params:=/path/to/my_mission.yaml
    ros2 launch dd_mission mission.launch.py track:=beginner # 정밀 주차 초급 트랙 (정면 근접 정지)
    ros2 launch dd_mission mission.launch.py parking:=false  # 주차기 없이 (미션은 parking_mode:=skip 으로)

UI 창을 닫으면 launch 전체가 끝난다. 이때 미션 노드는 진행 중인 Nav2 goal 을 취소하고 종료한다
(로봇이 마지막 goal 을 혼자 계속 따라가지 않게).

UI 없이 명령 (가이드 옵션 B 대신):
    ros2 service call /mission/start  std_srvs/srv/Trigger
    ros2 service call /mission/cancel std_srvs/srv/Trigger
    ros2 service call /mission/home   std_srvs/srv/Trigger
"""
import os
import re
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, Shutdown
from launch.conditions import IfCondition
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


def mission_node(context):
    cfg = os.path.join(get_package_share_directory('dd_mission'), 'config')
    params = LaunchConfiguration('params').perform(context)
    if params:
        files = [params]
    else:
        world = os.path.basename(LaunchConfiguration('world').perform(context))
        world = world[:-4] if world.endswith('.sdf') else world
        choices = ' / '.join(WORLD_PARAMS)
        how = f'world:={world}'
        if world == 'auto':
            found = detect_world()
            if not found:
                raise RuntimeError('실행 중인 Gazebo world 를 찾지 못했습니다. bringup 을 먼저 띄우거나 '
                                   f'world:=<{choices}> 를 직접 주세요.')
            if len(found) > 1:
                raise RuntimeError(f'Gazebo world 가 여러 개 보입니다 ({", ".join(found)}). '
                                   f'world:=<{choices}> 를 직접 주세요.')
            world, how = found[0], f'실행 중인 Gazebo world = {found[0]}'
        if world not in WORLD_PARAMS:
            raise RuntimeError(f'{how}: 이 world 용 미션 설정이 없습니다 (테이블이 없는 world). '
                               f'미션은 {choices} 에서 돌릴 수 있습니다. 다른 설정은 params:=<파일>.')
        files = [os.path.join(cfg, f) for f in WORLD_PARAMS[world]]
        info = [LogInfo(msg=f'[dd_mission] {how} -> 미션 설정: {", ".join(WORLD_PARAMS[world])}')]
        return info + [Node(package='dd_mission', executable='mission_action_client',
                            name='mission_action_client', output='screen', emulate_tty=True,
                            parameters=files)]
    return [Node(package='dd_mission', executable='mission_action_client', name='mission_action_client',
                 output='screen', emulate_tty=True, parameters=files)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='auto',
                              description='테이블 좌표를 고른다: auto (실행 중인 Gazebo 에서 알아냄) | '
                                          'dd_outdoor | three_tables'),
        DeclareLaunchArgument('params', default_value='',
                              description='미션 설정 파일을 직접 지정 (주면 world 인자는 무시)'),
        DeclareLaunchArgument('parking_params', default_value=os.path.join(
            get_package_share_directory('dd_mission'), 'config', 'parking.yaml')),
        DeclareLaunchArgument('ui', default_value='true', description='Qt 미션 UI 를 띄움'),
        DeclareLaunchArgument('parking', default_value='true', description='정밀 주차기 (실습 5) 를 띄움'),
        DeclareLaunchArgument('track', default_value='expert', description='주차 트랙: expert | beginner'),
        # world 확인이 실패하면 여기서 launch 가 끝난다. 다른 노드보다 먼저 둬야 한다
        # (뒤에 두면 이미 뜬 주차기가 고아 프로세스로 남는다).
        OpaqueFunction(function=mission_node),
        Node(package='dd_mission', executable='parking_controller', name='parking_controller',
             output='screen', emulate_tty=True,
             parameters=[LaunchConfiguration('parking_params'), {'track': LaunchConfiguration('track')}],
             condition=IfCondition(LaunchConfiguration('parking'))),
        Node(package='dd_mission', executable='mission_ui', name='mission_ui', output='screen',
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('ui')),
             on_exit=Shutdown(reason='미션 UI 닫힘')),
    ])
