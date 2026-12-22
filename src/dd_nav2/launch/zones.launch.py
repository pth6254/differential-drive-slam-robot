"""진입 금지 / 감속 구역 마스크 서버 (Nav2 costmap 필터용).

    keepout_mask_server  (map_server)               : /keepout_filter_mask  (0=통과, 100=금지)
    keepout_filter_info  (costmap_filter_info_server): /costmap_filter_info  -> KeepoutFilter 가 구독
    speed_mask_server    (map_server)               : /speed_filter_mask    (0=제한 없음, 1~100=%)
    speed_filter_info    (costmap_filter_info_server): /speed_filter_info    -> SpeedFilter 가 구독
    lifecycle_manager_zones                         : 위 4개를 켠다

mask_topic 은 반드시 '/' 로 시작 (상대 이름이면 costmap 이 /local_costmap/... 에서 찾아 못 받음).
마스크는 dd_navigation 의 zones 도구가 zones.yaml 로부터 만든다. robot.launch.py 가 알아서 띄운다.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# 마스크는 한 번 보내면 끝이라 생존 신호(bond)가 필요 없다. 켜 두면 가만히 있어도 Pi 의 CPU 를 계속 쓴다
NO_BOND = {'bond_heartbeat_period': 0.0}


def generate_launch_description():
    sim = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    names = ['keepout_mask_server', 'keepout_filter_info', 'speed_mask_server', 'speed_filter_info']
    return LaunchDescription([
        DeclareLaunchArgument('keepout_mask', description='keepout.yaml 전체 경로'),
        DeclareLaunchArgument('speed_mask', description='speed.yaml 전체 경로'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='nav2_map_server', executable='map_server', name='keepout_mask_server', output='screen',
             parameters=[{'use_sim_time': sim, **NO_BOND, 'yaml_filename': LaunchConfiguration('keepout_mask'),
                          'topic_name': 'keepout_filter_mask', 'frame_id': 'map'}]),
        Node(package='nav2_map_server', executable='costmap_filter_info_server', name='keepout_filter_info',
             output='screen',
             parameters=[{'use_sim_time': sim, **NO_BOND, 'type': 0,           # 0 = 진입 금지
                          'filter_info_topic': 'costmap_filter_info', 'mask_topic': '/keepout_filter_mask',
                          'base': 0.0, 'multiplier': 1.0}]),
        Node(package='nav2_map_server', executable='map_server', name='speed_mask_server', output='screen',
             parameters=[{'use_sim_time': sim, **NO_BOND, 'yaml_filename': LaunchConfiguration('speed_mask'),
                          'topic_name': 'speed_filter_mask', 'frame_id': 'map'}]),
        Node(package='nav2_map_server', executable='costmap_filter_info_server', name='speed_filter_info',
             output='screen',
             # 1 = 최고 속도의 % 로 제한. 속도 제한 = base + multiplier * 마스크 값 = 마스크 값 (%)
             parameters=[{'use_sim_time': sim, **NO_BOND, 'type': 1,
                          'filter_info_topic': 'speed_filter_info', 'mask_topic': '/speed_filter_mask',
                          'base': 0.0, 'multiplier': 1.0}]),
        # nav2.launch.py 와 같은 이유로 3초 늦게 시작 요청
        TimerAction(period=3.0, actions=[Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_zones',
            output='screen', parameters=[{'use_sim_time': sim, 'bond_timeout': 0.0, 'autostart': True, 'node_names': names}])]),
    ])
