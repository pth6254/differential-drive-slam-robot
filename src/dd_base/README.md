# dd_base

실차 하드웨어 드라이버. 시뮬레이션의 Gazebo DiffDrive 플러그인, IMU, 라이다 센서를 대신한다.

```
Raspberry Pi 4
 ├─ 40핀 GPIO UART (/dev/serial0) ── Waveshare General Driver for Robots (ESP32) ── 모터, IMU
 └─ USB (/dev/dd_lidar)           ── YDLIDAR G4 라이다 (CP2102, 230400 bps). 예전 LD19 는 lidar_model:=ld19
```

```bash
ros2 launch dd_base base.launch.py        # base_driver + yd_lidar
```

| 노드 | 발행 / 구독 |
|---|---|
| `base_driver` | `/cmd_vel` → 모터, `/odom` + TF `odom → base_footprint`, `/imu/data`, `/battery` |
| `yd_lidar` (LD19 는 `ld_lidar`) | `/scan` (`laser_link`, 720칸, 약 7 Hz) |

| 방향 | ROS 토픽 | 보드 JSON |
|---|---|---|
| ROS → 보드 | `/cmd_vel` (Twist) | `{"T":13,"X":<m/s>,"Z":<rad/s>}` (20 Hz 재전송, 0.5 s 끊기면 정지) |
| 보드 → ROS | `/odom` + TF `odom → base_footprint` | `T:1001` 의 `odl`, `odr` (바퀴 누적 거리) |
| 보드 → ROS | `/imu/data` (`base_link`) | `T:1001` 의 `ax..az`, `gx..gz` (QMI8658C) |
| 보드 → ROS | `/battery` (BatteryState) | `T:1001` 의 `v` |

> 보드에 먼저 [firmware/dd_hat](../../firmware/README.md) 을 올려야 한다. 바퀴는 ST3215 버스 서보 2개.

## 1. Raspberry Pi 4 시리얼 설정 (Ubuntu 24.04)

HAT 을 40핀 헤더에 꽂으면 ESP32 UART 가 GPIO14/15 에 연결된다. 이 핀은 `/dev/serial0` (= `ttyS0`) 이다.
`/boot/firmware/config.txt` 에 `enable_uart=1` 이 있고 `cmdline.txt` 에 `console=serial0,...` 이 없으면 된다.

```bash
ls -l /dev/serial0                   # -> ttyS0
sudo usermod -aG dialout $USER       # 다시 로그인해야 적용
sudo apt install python3-serial
```

GPIO 대신 보드의 **ESP32 USB-C 포트**를 연결해도 된다. 이 경우 `port:=/dev/ttyUSB0`.
(보드의 다른 USB-C 는 **LiDAR 용** CP2102 이다. 헷갈리지 않게 `ls -l /dev/serial/by-id/` 로 확인)

## 2. 라이다 장치 이름 고정 (udev)

```bash
sudo cp $(ros2 pkg prefix dd_base)/share/dd_base/udev/99-dd-robot.rules /etc/udev/rules.d/
sudo udevadm control --reload && sudo udevadm trigger
ls -l /dev/dd_lidar /dev/dd_base
```

라이다 방향 확인: `ros2 launch dd_base base.launch.py` 를 켜고 RViz 에서 `/scan` 을 본다 (Fixed Frame `laser_link`).
로봇 정면에 손을 대면 점이 +x(빨간 축) 쪽에, 왼쪽에 대면 +y(초록 축) 쪽에 떠야 한다.
좌우가 뒤집혔으면 `reverse`, 돌아가 있으면 `angle_offset_deg` 를 조정한다.

## 3. 보드 응답 확인

```bash
ros2 run dd_base serial_probe                      # T:1001 피드백, 필드명, 주기 출력
ros2 run dd_base serial_probe --send '{"T":13,"X":0.1,"Z":0}' --seconds 2   # 바퀴를 띄우고 테스트
```

## 4. 보정 (config/base.yaml)

| 파라미터 | 맞추는 방법 |
|---|---|
| 바퀴 지름 | 펌웨어 설정 `wheel_d`. 직진시켜 실제 거리와 `/odom` 을 비교해 비율만큼 고친다 |
| 바퀴 방향 | 펌웨어 설정 `dirl`, `dirr`. 명령과 엔코더 부호가 함께 바뀌므로 `invert_left/right` 는 false 로 둔다 |
| `wheel_separation` | 실측 후, 제자리 10바퀴 회전시켜 `/odom` yaw 가 실제보다 크면 값을 키운다. 펌웨어 `track` 도 같은 값으로 |
| `imu_flip_z` | 위에서 볼 때 반시계로 돌릴 때 `gz` 가 음수면 true |
| `yaw_source` | 바퀴가 미끄러지는 바닥이면 `imu` |

```bash
ros2 launch dd_base base.launch.py
ros2 run dd_teleop wasd_teleop       # 다른 터미널
ros2 topic echo /odom --field pose.pose
```

## 5. 실차 SLAM

```bash
# Pi 에서 (하드웨어 + 로봇 모델 + Cartographer, 설정: dd_slam/config/dd_cartographer_real.lua)
ros2 launch dd_bringup robot.launch.py

# 노트북에서 (Pi 와 같은 Wi-Fi, 같은 ROS_DOMAIN_ID)
rviz2 -d $(ros2 pkg prefix dd_slam)/share/dd_slam/rviz/slam.rviz
ros2 run dd_teleop wasd_teleop --ros-args -p real:=true     # 실차 속도

# 지도 저장 (SLAM 을 끄기 전에) -> ~/DD_SLAM/maps/room1/map.yaml
ros2 launch dd_bringup save_map.launch.py name:=room1
```

자율주행 (Nav2, 설정: dd_nav2/config/dd_nav2_params_real.yaml):

```bash
ros2 launch dd_bringup robot.launch.py nav:=true                       # 지도를 만들면서
ros2 launch dd_bringup robot.launch.py nav:=true map:=room1             # 저장 지도에서, 새로운 곳은 이어 그린다. 시작 위치 x:= y:= yaw:=
ros2 launch dd_bringup robot.launch.py nav:=topic                      # 단순 이동 (nav:=action 도 같음). 장애물을 돌아가지 못하고 앞 12 cm 에서 멈춘다
```

목표는 노트북 RViz 의 **2D Goal Pose** 로 찍는다. 저장 지도 모드는 지도를 만들기 시작한 자리에 차를 놓고 켠다.
이어 그린 지도는 끄기 전에 `save_map.launch.py name:=room1 overwrite:=true` 로 저장한다. `update:=false` 면 지도를 고정한다 (AMCL).
라이다보다 낮은 물체(약 20 cm 아래)와 계단은 보지 못한다.

### 진입 금지 / 감속 구역

`maps/<이름>/zones.yaml` 에 다각형 좌표(map 기준, m)로 적는다. `map:=<이름>` 으로 자율주행을 켜면 자동으로 적용된다
(Nav2 KeepoutFilter / SpeedFilter, `zones:=false` 로 끔).

```bash
# Pi 에서 (자율주행이 켜져 있으면 바로 반영, 꺼져 있으면 다음 실행 때 반영)
ros2 run dd_navigation zones room2 draw        # RViz [Publish Point] 로 꼭짓점을 찍고 Enter -> k(금지) / s(감속, %)
ros2 run dd_navigation zones room2 list
ros2 run dd_navigation zones room2 delete <번호>
ros2 run dd_navigation zones room2 build       # zones.yaml 을 손으로 고쳤을 때
```

- 금지 구역은 `keepout_margin` (기본 0.15 m) 만큼 넓혀서 막는다. Nav2 는 차 '중심' 만 검사하므로 차체(반경 0.14 m)가 넘어가지 않게.
- 감속 구역의 % 는 평소 최고 속도(0.10 m/s) 기준. 겹치면 작은 값.
- 금지 구역은 경로 계획과 가까운 곳 회피에만 쓰인다. 정위치 / 직접 조종(wasd_teleop)은 막지 않는다.
- 차가 금지 구역 안에서 출발하면 경로를 만들지 못한다. 손으로 밖으로 옮긴다.
- RViz (slam.rviz) 의 Keepout Zones / Speed Zones 로 구역이 보인다.

### 웹 화면으로 조작 (dd_ui)

```bash
# Pi 에서. tmux 안에서 켜면 VS Code / SSH 가 끊겨도 꺼지지 않는다 (다시 보기: tmux attach -t ui)
tmux new -s ui
ros2 run dd_ui web_ui                # 나온 주소와 PIN 으로 같은 Wi-Fi 의 노트북 / 휴대폰 브라우저에서 접속
cat ~/.ros/dd_ui_events.log          # 무엇이 언제 왜 켜지고 꺼졌는지

# (선택) Pi 를 켤 때마다 저절로 켜지게 등록. 해제: 뒤에 remove
bash ~/DD_SLAM/src/dd_ui/install_service.sh
```

로봇 켜기 / 끄기, 수동 조종, 목표 찍기, 위치 맞추기, 구역 그리기, 지도 저장을 화면에서 한다.
로봇 프로그램의 출력은 `~/.ros/dd_ui_robot.log` 에 남는다 (화면의 [실행 기록]). PIN 은 `~/.ros/dd_ui_pin`.
통신은 암호화되지 않으므로 믿는 Wi-Fi 에서만 쓴다. [정지] 는 소프트웨어 정지이고, 비상 정지는 12 V 전원이다.

## 6. 실차 미션 (여러 자리 순회 + 정밀 주차)

저장 지도로 `robot.launch.py nav:=true map:=room1` 을 띄운 채로:

```bash
ros2 run dd_mission record_table home      # 출발 자리에 세우고
ros2 run dd_mission record_table 1         # 면을 정면으로 보고 약 0.4 m 앞에 세우고 (2, 3, ... 도 같게)
ros2 launch dd_mission mission.launch.py world:=real                  # 순회 + 정밀 주차
ros2 launch dd_mission mission.launch.py world:=real parking:=false   # 들르기만
ros2 service call /mission/start std_srvs/srv/Trigger                 # 시작 (/mission/cancel, /mission/home)
```

위치는 `~/dd_tables.yaml` 에 저장된다. 정밀 주차는 라이다 높이(약 20 cm)에 폭 0.4 m 이상인 평평한 면이 필요하다.
UI 는 화면이 있는 노트북에서 `ros2 run dd_mission mission_ui`.

### 가르친 자리 정위치 (작업 위치에 정확히 서기)

작업 위치에서 본 주변 모양 (책상 다리, 벽 등) 을 저장해 두고, 그 모양에 맞춰 같은 자리, 같은 방향으로 선다.

```bash
# 저장: robot.launch.py nav:=true map:=<이름> 을 띄우고 차를 작업 위치에 정확히 세운 뒤
ros2 run dd_mission record_table 1 --dock              # 출발 자리는 record_table home
# 실행: 자율주행 -> 정위치 -> 5 초 대기 (work_time) -> 물러나기 -> 다음 자리 -> 복귀
ros2 launch dd_mission mission.launch.py world:=real track:=teach
ros2 service call /mission/start std_srvs/srv/Trigger
```

지도 없이 정위치만 시험: `robot.launch.py slam:=false` + `record_table 1 --scan-only` + 아래 parking_controller 를 `track:=teach` 로.

### 물체 앞 정위치 (로봇팔 준비)

물체 앞면의 가운데를 정면으로 보고 `target_gap` 에 선다. 앞면이 평평하고 바닥에서 20 cm 보다 높아야 한다.
라이다는 크기와 위치만 알 뿐 무엇인지는 구분하지 못한다. 설정: `dd_mission/config/parking_real.yaml` 의 `object_*`.

```bash
# robot.launch.py 를 띄우고, 물체를 정면 0.5 ~ 0.9 m 에 두고
ros2 run dd_mission parking_controller --ros-args \
  --params-file $(ros2 pkg prefix dd_mission)/share/dd_mission/config/parking_real.yaml -p track:=object
ros2 service call /park/start dd_interfaces/srv/Park "{table_id: 1}"     # 시작
ros2 service call /park/cancel std_srvs/srv/Trigger                      # 정지
ros2 service call /park/undock std_srvs/srv/Trigger                      # 물러나기
ros2 topic echo /park/object                                             # 물체의 위치 (base_footprint)
```

Pi 에는 Gazebo 를 설치하지 않아도 된다. 빌드는 필요한 패키지만:

```bash
rosdep install --from-paths src --ignore-src -r -y --skip-keys "ros_gz_sim ros_gz_bridge"
colcon build --symlink-install --packages-up-to dd_bringup dd_mission
```

### 내 위치 찾기 (차를 들어 옮겼을 때)

웹 화면 더보기 → **내 위치 찾기**. 라이다 한 바퀴를 저장 지도 전체와 비교해 후보를 보여 주고, 사람이 확인해야 적용한다.

- 고정 지도 (AMCL) 는 바로 위치를 옮긴다. 이어 그리는 지도 (`map.pbstream`) 는 저장된 지도에서 그 위치로 로봇을 다시 켜므로 **저장하지 않은 새 부분은 사라진다**.
- 비슷하게 생긴 곳이 여럿이면 후보가 여럿 나온다. 저장된 지도에 없는 곳은 찾지 못한다.
- 바퀴가 멈춰 있는데 IMU 가 0.4 초 넘게 흔들리면 옮겨진 것으로 보고 자율주행을 멈춘다. 기준값은 `dd_ui/web_ui.py` 의 `MoveWatch`.
- 저장된 지도로 켜면 준비된 직후 한 번, 지금 위치에서 라이다가 지도와 맞는지 자동으로 확인한다. 맞지 않으면 웹 화면의 목표를 받지 않는다 (RViz 에서 찍은 목표는 막지 못한다). 기준값은 `dd_ui/locate.py` 의 `HERE_OK`.

### 장소와 지도 관리 (웹 화면)

- **장소:** 저장된 지도로 자율주행 중 주행 탭의 `+ 지금 위치 저장`, 또는 지도를 누르고 `장소로 저장`. 장소 버튼을 누르고 `여기로 이동` 을 눌러야 출발한다. `maps/<지도>/places.yaml` 에 지도마다 따로 저장한다.
- **지도 탭:** 저장, 이름 변경, 삭제, 점 지우기. 삭제하면 `maps/.trash/` 로 옮기며, 휴지통에서 복구하거나 완전히 지운다. 사용 중인 지도는 바꿀 수 없다.
- **점 지우기** 는 `map.pgm` 의 벽만 빈 곳으로 바꾼다 (처음 지도는 `map_original.pgm`). `map.pbstream` 은 그대로이므로 `새로운 곳 이어 그리기` 를 끄고 (`update:=false`) 켤 때만 주행에 반영된다.
