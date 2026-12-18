import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('dd_slam')
    # 시뮬레이션은 true (기본), 실차(dd_bringup/robot.launch.py)는 false
    use_sim_time = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}

    # 1) SLAM 본체: /scan + /odom + /imu/data -> 서브맵, map->odom TF
    cartographer = Node(
        package='cartographer_ros', executable='cartographer_node',
        parameters=[use_sim_time],
        arguments=['-configuration_directory', os.path.join(pkg, 'config'),
                   '-configuration_basename', LaunchConfiguration('config')],
        remappings=[('scan', '/scan'), ('odom', '/odom'), ('imu', '/imu/data')],
        output='screen',
    )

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
        cartographer, occupancy_grid, rviz,
    ])
