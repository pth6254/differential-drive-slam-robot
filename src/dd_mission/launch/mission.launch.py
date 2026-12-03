"""미션 노드 + 정밀 주차기 + 미션 UI 실행. config/mission.yaml, config/parking.yaml 을 읽는다.

    ros2 launch dd_mission mission.launch.py                 # 미션 노드 + UI (START 를 누르면 시작)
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

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=os.path.join(
            get_package_share_directory('dd_mission'), 'config', 'mission.yaml')),
        DeclareLaunchArgument('parking_params', default_value=os.path.join(
            get_package_share_directory('dd_mission'), 'config', 'parking.yaml')),
        DeclareLaunchArgument('ui', default_value='true', description='Qt 미션 UI 를 띄움'),
        DeclareLaunchArgument('parking', default_value='true', description='정밀 주차기 (실습 5) 를 띄움'),
        DeclareLaunchArgument('track', default_value='expert', description='주차 트랙: expert | beginner'),
        Node(package='dd_mission', executable='parking_controller', name='parking_controller',
             output='screen', emulate_tty=True,
             parameters=[LaunchConfiguration('parking_params'), {'track': LaunchConfiguration('track')}],
             condition=IfCondition(LaunchConfiguration('parking'))),
        Node(package='dd_mission', executable='mission_action_client', name='mission_action_client',
             output='screen', emulate_tty=True, parameters=[LaunchConfiguration('params')]),
        Node(package='dd_mission', executable='mission_ui', name='mission_ui', output='screen',
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('ui')),
             on_exit=Shutdown(reason='미션 UI 닫힘')),
    ])
