"""실차 지도 저장. SLAM 을 끄기 전에 실행한다.

    ros2 launch dd_bringup save_map.launch.py name:=room1                  # -> <지도 폴더>/room1/map.{pgm,yaml}
    ros2 launch dd_bringup save_map.launch.py name:=room1 overwrite:=true  # 같은 이름을 덮어쓰기

지도 폴더: DD_MAPS_DIR, 없으면 ~/DD_SLAM/maps, 그것도 없으면 ~/slam_ws/maps (robot.launch.py 의 map:=<이름> 과 같다)
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def maps_dir():
    if os.environ.get('DD_MAPS_DIR'):
        return os.path.expanduser(os.environ['DD_MAPS_DIR'])
    pi = os.path.expanduser('~/DD_SLAM/maps')
    return pi if os.path.isdir(pi) else os.path.expanduser('~/slam_ws/maps')


def setup(context):
    name = LaunchConfiguration('name').perform(context)
    if not name or '/' in name or name.startswith('.'):
        raise RuntimeError(f'지도 이름이 잘못됐습니다: "{name}"')
    folder = os.path.join(maps_dir(), name)
    if os.path.exists(os.path.join(folder, 'map.yaml')) and \
            LaunchConfiguration('overwrite').perform(context).lower() != 'true':
        raise RuntimeError(f'같은 이름의 지도가 있습니다: {folder}. 다른 이름을 쓰거나 overwrite:=true')
    os.makedirs(folder, exist_ok=True)
    return [LogInfo(msg=f'[dd_bringup] 지도 저장 -> {folder}/map.yaml'),
            Node(package='nav2_map_server', executable='map_saver_cli', output='screen',
                 arguments=['-f', os.path.join(folder, 'map')], parameters=[{'save_map_timeout': 10.0}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('name', description='지도 이름 (폴더 이름)'),
        DeclareLaunchArgument('overwrite', default_value='false'),
        OpaqueFunction(function=setup),
    ])
