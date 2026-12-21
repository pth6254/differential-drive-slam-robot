"""저장 지도 모드: map_server(/map) + AMCL(TF map->odom).

SLAM(Cartographer) 대신 이것을 띄우면, 미리 만든 지도 위에서 Nav2 를 쓸 수 있다 (가이드 6장).
초기 위치는 로봇 스폰 위치(x, y, yaw)로 자동 설정한다. 틀리면 RViz '2D Pose Estimate' 로 다시 찍는다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)
    params = arg('params_file')
    sim_time = arg('use_sim_time').lower() == 'true'
    map_yaml = arg('map')
    if not os.path.isfile(map_yaml):
        raise RuntimeError(f'지도 파일이 없습니다: {map_yaml}')
    init = {'x': float(arg('x')), 'y': float(arg('y')), 'z': 0.0, 'yaw': float(arg('yaw'))}
    return [
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[params, {'use_sim_time': sim_time, 'yaml_filename': map_yaml}]),
        Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
             parameters=[params, {'use_sim_time': sim_time, 'initial_pose': init}]),
        # nav2.launch.py 와 같은 이유로 3초 늦게 (노드끼리 연결된 뒤 시작 요청)
        TimerAction(period=3.0, actions=[Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_localization', output='screen',
            parameters=[{'use_sim_time': sim_time, 'autostart': True,
                         'node_names': ['map_server', 'amcl']}])]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', description='map.yaml 전체 경로'),
        DeclareLaunchArgument('params_file', default_value=os.path.join(
            get_package_share_directory('dd_nav2'), 'config', 'dd_nav2_params.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='true', description='실차는 false'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        OpaqueFunction(function=setup),
    ])
