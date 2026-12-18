# Differential Drive SLAM Robot

차동구동(differential drive) 로봇이 **스스로 지도를 만들고(SLAM), 그 지도 위에서 목적지까지 주행(Navigation)** 하는 과정을
ROS 2 Jazzy 와 Gazebo Sim 으로 구현한 프로젝트입니다.

로봇 모델(URDF) 설계부터 시뮬레이션, 키보드 조종, Cartographer 2D SLAM, AMCL 위치추정, Nav2 자율주행,
그리고 LiDAR 로 테이블에 15 cm 간격으로 붙는 정밀 주차 미션까지 한 워크스페이스에 담았습니다.

<p align="center">
  <img src="src/dd_description/docs/dd_robot_gazebo.png" width="45%" alt="dd 로봇 (Gazebo)">
  <img src="src/dd_description/docs/dd_robot_rviz.png" width="45%" alt="dd 로봇 (RViz)">
</p>

## 프로젝트 흐름

```mermaid
flowchart LR
    A[로봇 모델<br>URDF + 센서] --> B[Gazebo Sim<br>실내 / 미로 / 실외]
    B --> C[WASD 조종]
    C --> D[Cartographer SLAM<br>지도 작성]
    D --> E[지도 저장]
    E --> F[AMCL 위치추정]
    D --> G[Nav2 자율주행]
    F --> G
    G --> H[테이블 순회 미션<br>+ 정밀 주차]
```

| 단계 | 내용 | 패키지 |
|---|---|---|
| 1. 모델링 | 차동구동 로봇 URDF, LiDAR · IMU 센서 | `dd_description` |
| 2. 시뮬레이션 | Gazebo world 4종, ROS ↔ Gazebo 토픽 연결 | `dd_gazebo` |
| 3. 수동 주행 | 누르고 있는 동안만 움직이는 WASD 조종 | `dd_teleop` |
| 4. SLAM | LiDAR + IMU + 오도메트리로 2D 점유 격자 지도 작성 | `dd_slam` |
| 5. 위치추정 | 저장한 지도에서 AMCL 로 로봇 위치 추정 | `dd_nav2` |
| 6. 자율주행 | 직접 만든 Go-to-Goal(P제어) → Nav2 경로 계획 · 장애물 회피 | `dd_navigation`, `dd_nav2` |
| 7. 미션 | 테이블 순회 상태 머신, failsafe, LiDAR 정밀 주차, Qt UI | `dd_mission` |

## 로봇 사양

| 항목 | 값 |
|---|---|
| 구동 방식 | 차동구동 (좌우 구동 바퀴 2개 + 앞뒤 캐스터) |
| 몸체 | 0.5 × 0.3 × 0.15 m, 3.0 kg |
| 바퀴 | 반지름 0.075 m, 바퀴 간격 0.35 m |
| LiDAR | 2D 360°, 360 샘플, 10 Hz (`/scan`) |
| IMU | 100 Hz (`/imu/data`) |
| 오도메트리 | Gazebo DiffDrive (`/odom`, TF `odom → base_footprint`) |
| 속도 명령 | `/cmd_vel` |

TF 구조: `map → odom → base_footprint → base_link → laser_link`
(`map → odom` 은 SLAM 중에는 Cartographer, 저장 지도 주행 중에는 AMCL 이 발행)

## 개발 환경

- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Sim (Harmonic), `ros_gz`
- Cartographer, Nav2 (SmacPlanner2D + Regulated Pure Pursuit)

## 패키지 구성

```
slam_ws/
├── maps/                  저장한 지도 (three_tables)
└── src/
    ├── dd_description/    로봇 URDF, 메시, RViz 표시
    ├── dd_gazebo/         world, 3D 모델, ros_gz bridge
    ├── dd_slam/           Cartographer 설정
    ├── dd_nav2/           Nav2 파라미터, SLAM 연동 / AMCL launch
    ├── dd_navigation/     P제어 Go-to-Goal (토픽 / action)
    ├── dd_teleop/         WASD 키보드 조종
    ├── dd_interfaces/     GoToGoal.action, Park.srv
    ├── dd_mission/        테이블 순회 미션, 정밀 주차, Qt UI
    └── dd_bringup/        전체를 한 번에 띄우는 launch
```

| 패키지 | 빌드 | 주요 실행 파일 |
|---|---|---|
| [dd_description](src/dd_description) | ament_cmake | `display.launch.py` |
| [dd_gazebo](src/dd_gazebo) | ament_cmake | `sim.launch.py` |
| [dd_slam](src/dd_slam) | ament_cmake | `slam.launch.py` |
| [dd_nav2](src/dd_nav2) | ament_cmake | `nav2.launch.py`, `localization.launch.py` |
| [dd_navigation](src/dd_navigation) | ament_python | `go_to_goal_topic`, `go_to_goal_action_server`, `go_to_goal_action_client` |
| [dd_teleop](src/dd_teleop) | ament_python | `wasd_teleop` |
| [dd_interfaces](src/dd_interfaces) | ament_cmake | (인터페이스 정의) |
| [dd_mission](src/dd_mission) | ament_python | `mission.launch.py`, `mission_action_client`, `parking_controller`, `mission_ui` |
| [dd_bringup](src/dd_bringup) | ament_cmake | `bringup.launch.py` |

## 설치

```bash
# 폴더 이름을 slam_ws 로 두면 map:=<이름> 이 바로 maps/ 를 찾는다
git clone https://github.com/pth6254/differential-drive-slam-robot.git ~/slam_ws
cd ~/slam_ws

source /opt/ros/jazzy/setup.bash
sudo apt update
rosdep install --from-paths src --ignore-src -r -y

colcon build --symlink-install
source install/setup.bash
```

다른 위치에 clone 했다면 `export DD_MAPS_DIR=<clone 경로>/maps` 로 지도 폴더를 알려 줍니다.

## 실행

### 1. SLAM 으로 지도 만들기

```bash
ros2 launch dd_bringup bringup.launch.py
```

기본 world 는 실외 마을(`dd_outdoor.sdf`)입니다. 모델이 많아 Gazebo 로딩에 시간이 걸리고, SLAM 은 20초 뒤에 시작합니다.

Gazebo, Cartographer, RViz, 조종 창이 함께 뜹니다. 조종 창에서 `W` `A` `S` `D` 로 돌아다니면 RViz 에 지도가 그려집니다.

| 키 | 동작 |
|---|---|
| `W` / `S` | 전진 / 후진 |
| `A` / `D` | 좌회전 / 우회전 |
| `Q` / `E` | 전진 + 좌회전 / 전진 + 우회전 |
| `Shift` + 키 | 빠르게 |
| `Space` | 즉시 정지 |

다른 world 에서 실행:

```bash
ros2 launch dd_bringup bringup.launch.py world:=dd_world.sdf      # 실내 (가볍게 바로 뜸)
ros2 launch dd_bringup bringup.launch.py world:=dd_maze.sdf       # 미로
ros2 launch dd_bringup bringup.launch.py world:=three_tables.sdf  # 테이블 3개가 있는 방
```

아래는 기본 world 인 실외 마을입니다.

<p align="center">
  <img src="src/dd_gazebo/docs/dd_outdoor_overview.png" width="32%" alt="실외 world 전경">
  <img src="src/dd_gazebo/docs/dd_outdoor_street.png" width="32%" alt="실외 world 거리">
  <img src="src/dd_gazebo/docs/dd_outdoor_topdown.png" width="32%" alt="실외 world 위에서 본 모습">
</p>

### 2. 지도 저장

Cartographer 를 끄기 전에 저장합니다.

```bash
ros2 run nav2_map_server map_saver_cli -f ~/slam_ws/maps/<이름>/map \
  --ros-args -p use_sim_time:=true -p save_map_timeout:=10.0
```

### 3. 자율주행

RViz 의 **2D Goal Pose** 로 목표를 찍으면 로봇이 이동합니다. 기본은 Nav2 이고, `nav:=` 로 방식을 바꿉니다.

```bash
ros2 launch dd_bringup bringup.launch.py               # Nav2 (기본): 경로 계획 + 장애물 회피
ros2 launch dd_bringup bringup.launch.py nav:=topic    # /goal_pose 를 직접 받아 P제어로 이동
ros2 launch dd_bringup bringup.launch.py nav:=action   # action server/client (feedback, cancel)
ros2 launch dd_bringup bringup.launch.py nav:=none     # 자동주행 없이 조종만
```

저장한 지도로 주행 (SLAM 대신 map_server + AMCL):

```bash
ros2 launch dd_bringup bringup.launch.py world:=three_tables.sdf map:=three_tables
```

### 4. 테이블 순회 미션

실외 마을 (기본). 저장 지도 없이 SLAM 을 켠 채로 주행합니다. 테이블 3개는 Home(스폰 위치) 근처 Main St 길가에 있습니다.

```bash
# 터미널 1: 시뮬레이터 + SLAM(Cartographer) + Nav2
ros2 launch dd_bringup bringup.launch.py teleop:=false

# 터미널 2: 미션 노드 + 정밀 주차기 + 미션 UI. START 를 누르면 시작
ros2 launch dd_mission mission.launch.py
```

실내 `three_tables` world (저장 지도 + AMCL). 미션 launch 는 실행 중인 Gazebo 의 world 를 보고 테이블 좌표를 자동으로 고릅니다.

```bash
ros2 launch dd_bringup bringup.launch.py world:=three_tables.sdf map:=three_tables teleop:=false
ros2 launch dd_mission mission.launch.py
```

Home 에서 출발해 테이블 1 → 2 → 3 을 차례로 방문하고 돌아옵니다. 각 테이블에서는

1. Nav2 로 테이블 앞 대기 위치(standby)까지 이동하고
2. LiDAR 로 테이블 면을 직선 피팅해 **옆면과 테이블 사이 15 cm, 평행 ±2°** 로 정밀 주차한 뒤
3. 테이블에서 빠져나와 다음 테이블로 갑니다.

주행이 막히거나 주차가 시간 안에 끝나지 않으면 failsafe 가 동작해 정지 후 Home 으로 돌아옵니다.
상태 머신, failsafe 기준, 주차 알고리즘은 [dd_mission/README.md](src/dd_mission/README.md),
테이블 좌표는 실외가 [mission_outdoor.yaml](src/dd_mission/config/mission_outdoor.yaml),
실내가 [maps/three_tables/README.md](maps/three_tables/README.md) 에 정리되어 있습니다.

### bringup.launch.py 주요 인자

| 인자 | 기본값 | 설명 |
|---|---|---|
| `world` | `dd_outdoor.sdf` | `dd_world.sdf` / `dd_maze.sdf` / `three_tables.sdf` 또는 전체 경로 |
| `slam` | `true` | Cartographer 실행 |
| `map` | (빈 값) | 지도 이름 또는 `map.yaml` 경로. 주면 SLAM 대신 AMCL |
| `nav` | `nav2` | `nav2` / `topic` / `action` / `none`. `nav2` 는 지도(SLAM 또는 `map`)가 필요 |
| `teleop` | `true` | WASD 조종 창 (gnome-terminal 필요) |
| `rviz` | `true` | RViz 실행 |
| `x`, `y`, `yaw` | `0.0` | 스폰 위치 |

## 서드파티 에셋

`src/dd_gazebo/models/` 아래의 `dd_terrain` 을 제외한 모델은
[Gazebo Fuel](https://app.gazebosim.org/OpenRobotics) 의 Open Robotics 공개 모델을
`tools/import_fuel_models.py` 로 가져와 재질만 PBR 로 바꾼 것입니다.
원작자 정보는 각 폴더의 `model.config` 를 따르며, 라이선스는 원 저작자의 것을 따릅니다.

## 라이선스

이 저장소의 코드는 [Apache License 2.0](LICENSE) 을 따릅니다 (위 서드파티 모델 제외).
