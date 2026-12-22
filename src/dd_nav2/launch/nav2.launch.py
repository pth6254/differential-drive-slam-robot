"""dd 로봇 Nav2 (SLAM과 함께 쓰는 방식).

지도와 위치는 Cartographer 가 준다 (/map, TF map->odom). 그래서 AMCL, map_server 는 띄우지 않는다.
Nav2 기본 launch(nav2_bringup/navigation_launch.py)에서 이 로봇에 필요한 노드만 골라 띄운다.

    planner_server     : 지도에서 목표까지 경로 계획 (global_costmap)
    controller_server  : 경로를 따라가는 속도 계산, 가까운 장애물 회피 (local_costmap)
    smoother_server    : 경로를 부드럽게
    behavior_server    : 막혔을 때 복구 동작 (제자리 회전, 후진, 대기)
    bt_navigator       : 위 과정을 순서대로 실행 (/goal_pose, navigate_to_pose action)
    velocity_smoother  : 가속 제한
    collision_monitor  : 마지막 충돌 방지 -> /cmd_vel
    lifecycle_manager  : 위 노드들을 순서대로 켠다

목표는 RViz 의 '2D Goal Pose' 버튼으로 찍는다 (/goal_pose -> bt_navigator).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

NODES = [
    # (패키지, 실행파일, 이름, 추가 리매핑)
    ('nav2_controller', 'controller_server', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_smoother', 'smoother_server', 'smoother_server', []),
    ('nav2_planner', 'planner_server', 'planner_server', []),
    ('nav2_behaviors', 'behavior_server', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_bt_navigator', 'bt_navigator', 'bt_navigator', []),
    ('nav2_velocity_smoother', 'velocity_smoother', 'velocity_smoother', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_collision_monitor', 'collision_monitor', 'collision_monitor', []),
]


def generate_launch_description():
    params = LaunchConfiguration('params_file')
    log_level = LaunchConfiguration('log_level')
    sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)

    nodes = [
        Node(package=pkg, executable=exe, name=name, output='screen',
             parameters=[params, {'use_sim_time': sim_time}],
             arguments=['--ros-args', '--log-level', log_level],
             remappings=remap)
        for pkg, exe, name, remap in NODES
    ]
    # lifecycle_manager 는 3초 늦게 띄운다. 노드들이 서로를 찾기(discovery) 전에 시작 요청을 보내면
    # "failed to send response to /controller_server/change_state" 로 응답이 사라져 시작이 멈출 때가 있다.
    nodes.append(TimerAction(period=3.0, actions=[Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_navigation', output='screen',
        arguments=['--ros-args', '--log-level', log_level],
        # bond_timeout: 기본 4초는 Pi 부하가 몰리면 멀쩡한 노드도 죽은 것으로 보고 Nav2 전체를 내린다
        parameters=[{'use_sim_time': sim_time, 'autostart': True, 'bond_timeout': 10.0,
                     'node_names': [name for _, _, name, _ in NODES]}])]))

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=os.path.join(
            get_package_share_directory('dd_nav2'), 'config', 'dd_nav2_params.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='true', description='실차는 false'),
        DeclareLaunchArgument('log_level', default_value='info'),
        *nodes,
    ])
