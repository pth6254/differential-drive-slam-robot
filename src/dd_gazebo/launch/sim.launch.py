import os
import shlex
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess,
                            OpaqueFunction, Shutdown, TimerAction)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_gazebo(context):
    """Gazebo + robot_state_publisher. world 인자가 파일 이름만 오면 dd_gazebo/worlds 에서 찾는다 (예: world:=dd_outdoor.sdf)."""
    gz_pkg = get_package_share_directory('dd_gazebo')
    world = LaunchConfiguration('world').perform(context)
    if not os.path.isabs(world):
        world = os.path.join(gz_pkg, 'worlds', world)
    gz_args = LaunchConfiguration('gz_args').perform(context)
    # Gazebo 를 셸 없이 직접 실행한다.
    # ros_gz_sim 의 gz_sim.launch.py 는 "/bin/sh -c ruby gz sim ..." 으로 띄워서, Ctrl-C 가 sh 에만 가고
    # gz sim 서버는 받지 못해 launch 를 꺼도 Gazebo 서버가 혼자 남는 일이 있었다.
    env = os.environ
    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', *shlex.split(gz_args), world],
        name='gazebo', output='screen',
        additional_env={'GZ_SIM_SYSTEM_PLUGIN_PATH': os.pathsep.join(
            [env.get('GZ_SIM_SYSTEM_PLUGIN_PATH', ''), env.get('LD_LIBRARY_PATH', '')])},
        sigterm_timeout='10',              # 큰 world 는 종료에 몇 초 걸린다
        on_exit=Shutdown(reason='Gazebo 종료'),   # Gazebo 창을 닫으면 launch 전체 종료
    )

    # 로봇 모델: 라이다 최대 거리만 인자로 바꿀 수 있게 한다 (실외는 8m로 부족)
    desc_pkg = get_package_share_directory('dd_description')
    with open(os.path.join(desc_pkg, 'urdf', 'dd.urdf')) as f:
        robot_desc = f.read()
    lidar_max = LaunchConfiguration('lidar_max').perform(context)
    assert '<max>8.0</max>' in robot_desc, 'dd.urdf 의 라이다 <max>8.0</max> 를 찾지 못함'
    robot_desc = robot_desc.replace('<max>8.0</max>', f'<max>{float(lidar_max)}</max>')

    # 로봇 모델 + 고정 TF 발행 (sim time 사용)
    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': robot_desc, 'use_sim_time': True}],
        output='screen',
    )
    return [gazebo, rsp]


def generate_launch_description():
    gz_pkg = get_package_share_directory('dd_gazebo')

    # world 안의 model://... 을 dd_gazebo/models 에서 찾도록 경로 추가
    model_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', os.path.join(gz_pkg, 'models'))
    # 로봇 메시(package://dd_description/meshes/...)를 Gazebo가 찾도록 share 폴더도 추가
    mesh_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        os.path.dirname(get_package_share_directory('dd_description')))

    # 1) Gazebo 실행 (-r: 바로 시뮬레이션 시작)  2) 로봇 모델 발행
    gazebo_and_robot = OpaqueFunction(function=launch_gazebo)

    # 3) Gazebo에 로봇 생성
    spawn = Node(
        package='ros_gz_sim', executable='create',
        arguments=['-topic', 'robot_description', '-name', 'dd',
                   '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                   '-z', '0.05', '-Y', LaunchConfiguration('yaw')],
        output='screen',
    )

    # 4) ROS <-> Gazebo 토픽 브리지
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        parameters=[{'config_file': os.path.join(gz_pkg, 'config', 'bridge.yaml'),
                     'use_sim_time': True}],
        output='screen',
    )

    # 5) RViz (라이다/TF 확인용)
    rviz = Node(
        package='rviz2', executable='rviz2',
        arguments=['-d', os.path.join(gz_pkg, 'rviz', 'sim.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    # 6) 3인칭 추적 카메라: Gazebo 화면이 게임처럼 로봇 뒤를 따라간다 (follow:=true)
    def gui_request(service, reqtype, req):
        return ExecuteProcess(cmd=['gz', 'service', '-s', service, '--reqtype', reqtype,
                                   '--reptype', 'gz.msgs.Boolean', '--timeout', '3000',
                                   '--req', req], output='log')
    follow = TimerAction(
        period=LaunchConfiguration('follow_delay'),
        actions=[
            gui_request('/gui/follow', 'gz.msgs.StringMsg', 'data: "dd"'),
            gui_request('/gui/follow/offset', 'gz.msgs.Vector3d', 'x: -2.5, y: 0.0, z: 1.2'),
        ],
        condition=IfCondition(LaunchConfiguration('follow')),
    )

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='dd_outdoor.sdf',
                              description='dd_gazebo/worlds 안의 파일 이름 또는 전체 경로'),
        DeclareLaunchArgument('gz_args', default_value='-r', description='"-r -s" = GUI 없이'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('follow', default_value='false',
                              description='Gazebo 화면이 로봇을 따라가게 함'),
        DeclareLaunchArgument('follow_delay', default_value='12.0'),
        DeclareLaunchArgument('lidar_max', default_value='8.0',
                              description='라이다 최대 거리(m). 실외는 30 권장'),
        model_path, mesh_path, gazebo_and_robot, spawn, bridge, rviz, follow,
    ])
