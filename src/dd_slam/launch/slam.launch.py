import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def setup_cartographer(context, pkg, use_sim_time):
    """SLAM 본체. load_state 가 있으면 저장된 지도를 고정해 두고 그 위에 새 궤적으로 이어 그린다."""
    arg = lambda n: LaunchConfiguration(n).perform(context)
    args = ['-configuration_directory', os.path.join(pkg, 'config'), '-configuration_basename', arg('config')]
    actions = []
    if arg('load_state'):
        args += ['-load_state_filename', arg('load_state'), '-load_frozen_state=true',
                 '-start_trajectory_with_default_topics=false']
        # 시작 위치를 알려 주고 새 궤적을 시작한다 (첫 지도를 그리기 시작한 자리 기준)
        half = float(arg('yaw')) / 2.0
        request = (f"{{configuration_directory: '{os.path.join(pkg, 'config')}', "
                   f"configuration_basename: '{arg('config')}', use_initial_pose: true, "
                   f"initial_pose: {{position: {{x: {float(arg('x'))}, y: {float(arg('y'))}, z: 0.0}}, "
                   f"orientation: {{x: 0.0, y: 0.0, z: {math.sin(half)}, w: {math.cos(half)}}}}}, "
                   'relative_to_trajectory_id: 0}')
        actions.append(ExecuteProcess(output='screen', cmd=[
            'ros2', 'service', 'call', '/start_trajectory', 'cartographer_ros_msgs/srv/StartTrajectory', request]))
    # /scan + /odom + /imu/data -> 서브맵, map->odom TF
    return [Node(package='cartographer_ros', executable='cartographer_node', parameters=[use_sim_time],
                 arguments=args, remappings=[('scan', '/scan'), ('odom', '/odom'), ('imu', '/imu/data')],
                 output='screen')] + actions


def generate_launch_description():
    pkg = get_package_share_directory('dd_slam')
    # 시뮬레이션은 true (기본), 실차(dd_bringup/robot.launch.py)는 false
    use_sim_time = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}

    # 1) SLAM 본체
    cartographer = OpaqueFunction(function=setup_cartographer, args=[pkg, use_sim_time])

    # 2) 서브맵을 합쳐 /map (OccupancyGrid) 발행
    occupancy_grid = Node(
        package='cartographer_ros', executable='cartographer_occupancy_grid_node',
        parameters=[use_sim_time],
        arguments=['-resolution', '0.05', '-publish_period_sec', '1.0'],
        output='screen',
    )

    # 3) RViz: 지도/라이다/로봇 확인
    rviz = Node(
        package='rviz2', executable='rviz2',
        arguments=['-d', os.path.join(pkg, 'rviz', 'slam.rviz')],
        parameters=[use_sim_time],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('config', default_value='dd_cartographer.lua',
                              description='dd_slam/config 안의 Cartographer 설정 파일 (실내/실외 공용)'),
        DeclareLaunchArgument('load_state', default_value='', description='이어 그릴 map.pbstream. 비우면 빈 지도'),
        DeclareLaunchArgument('x', default_value='0.0', description='load_state 일 때 시작 위치 (m)'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='rad'),
        cartographer, occupancy_grid, rviz,
    ])
