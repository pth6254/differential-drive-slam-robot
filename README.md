# dd 로봇 SLAM / Nav2 워크스페이스

차동구동(differential drive) **dd 로봇**을 Gazebo Sim 에서 띄우고
Cartographer SLAM 으로 지도를 만든 뒤, Nav2 로 테이블을 순회하며 정밀 주차하는 ROS 2 워크스페이스입니다.

<p align="center">
  <img src="src/dd_description/docs/dd_robot_gazebo.png" width="45%">
  <img src="src/dd_gazebo/docs/dd_outdoor_overview.png" width="45%">
</p>

- **환경**: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Sim (Harmonic)
- **주요 기능**: URDF 로봇 모델 · 실내/실외 world · WASD 조종 · Cartographer 2D SLAM · 저장 지도 + AMCL · Nav2 경로 계획 · Go-to-Goal(action) · 테이블 순회 미션 + LiDAR 정밀 주차 + Qt UI

## 패키지 구성

| 패키지 | 종류 | 내용 |
|---|---|---|
| [dd_description](src/dd_description) | ament_cmake | 로봇 URDF, 메시, RViz 표시 (`display.launch.py`) |
| [dd_gazebo](src/dd_gazebo) | ament_cmake | world(`dd_world`, `dd_maze`, `dd_outdoor`, `three_tables`), 모델, ros_gz bridge (`sim.launch.py`) |
| [dd_slam](src/dd_slam) | ament_cmake | Cartographer 설정 (`slam.launch.py`) |
| [dd_nav2](src/dd_nav2) | ament_cmake | Nav2 파라미터, SLAM 연동 / AMCL 위치추정 launch |
| [dd_bringup](src/dd_bringup) | ament_cmake | 전체를 한 번에 띄우는 `bringup.launch.py` |
| [dd_interfaces](src/dd_interfaces) | ament_cmake | `GoToGoal.action`, `Park.srv` |
| [dd_teleop](src/dd_teleop) | ament_python | WASD 키보드 조종 `wasd_teleop` |
| [dd_navigation](src/dd_navigation) | ament_python | P제어 Go-to-Goal (토픽 / action server / client) |
| [dd_mission](src/dd_mission) | ament_python | 테이블 순회 미션, 정밀 주차기, Qt 미션 UI → [자세한 설명](src/dd_mission/README.md) |

[maps/](maps) 에는 저장한 지도가 있습니다 (`three_tables` → [설명](maps/three_tables/README.md)).

## 설치

```bash
# 워크스페이스 이름을 slam_ws 로 두면 map:=<이름> 이 바로 maps/ 를 찾는다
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

```bash
# 1) 실내 world + SLAM + RViz + WASD 조종 창
ros2 launch dd_bringup bringup.launch.py

# 미로 / 실외 world
ros2 launch dd_bringup bringup.launch.py world:=dd_maze.sdf
ros2 launch dd_bringup bringup.launch.py world:=dd_outdoor.sdf

# 2) SLAM 중 Nav2 로 이동 (RViz '2D Goal Pose' 로 목표 지정)
ros2 launch dd_bringup bringup.launch.py nav:=nav2

# 3) 저장 지도 + AMCL + Nav2, 그리고 테이블 순회 미션
ros2 launch dd_bringup bringup.launch.py world:=three_tables.sdf map:=three_tables nav:=nav2 teleop:=false
ros2 launch dd_mission mission.launch.py      # 다른 터미널, UI 에서 START
```

`bringup.launch.py` 주요 인자

| 인자 | 기본값 | 설명 |
|---|---|---|
| `world` | `dd_world.sdf` | 이름에 `dd_outdoor` 가 들어가면 실외 설정 자동 적용 |
| `slam` | `true` | Cartographer 실행 |
| `map` | (빈 값) | 지도 이름 또는 `map.yaml` 경로. 주면 SLAM 대신 AMCL |
| `nav` | `none` | `topic` / `action` / `nav2` / `none` |
| `teleop` | `true` | WASD 조종 창 (gnome-terminal 필요) |
| `rviz` | `true` | RViz 실행 |
| `x`, `y`, `yaw` | `0.0` | 스폰 위치 |

## 지도 저장

```bash
ros2 run nav2_map_server map_saver_cli -f ~/slam_ws/maps/<이름>/map \
  --ros-args -p use_sim_time:=true -p save_map_timeout:=10.0
```

## 서드파티 에셋

`src/dd_gazebo/models/` 아래의 `dd_terrain` 을 제외한 모델은
[Gazebo Fuel](https://app.gazebosim.org/OpenRobotics) 의 Open Robotics 공개 모델을
`tools/import_fuel_models.py` 로 가져와 재질만 PBR 로 바꾼 것입니다.
원작자 정보는 각 폴더의 `model.config` 를 따르며, 라이선스는 원 저작자의 것을 따릅니다.

## 라이선스

이 저장소의 코드는 [Apache License 2.0](LICENSE) 을 따릅니다 (위 서드파티 모델 제외).
