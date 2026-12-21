# dd_base

실차 하드웨어 드라이버. 시뮬레이션의 Gazebo DiffDrive 플러그인, IMU, 라이다 센서를 대신한다.

```
Raspberry Pi 4
 ├─ 40핀 GPIO UART (/dev/ttyAMA0) ── Waveshare General Driver for Robots (ESP32) ── 모터, IMU
 └─ USB (/dev/dd_lidar)           ── LDROBOT LD19 / D500 라이다 (CP2102, 230400 bps)
```

```bash
ros2 launch dd_base base.launch.py        # base_driver + ld_lidar
```

| 노드 | 발행 / 구독 |
|---|---|
| `base_driver` | `/cmd_vel` → 모터, `/odom` + TF `odom → base_footprint`, `/imu/data`, `/battery` |
| `ld_lidar` | `/scan` (`laser_link`, 720칸, 약 6~10 Hz) |

| 방향 | ROS 토픽 | 보드 JSON |
|---|---|---|
| ROS → 보드 | `/cmd_vel` (Twist) | `{"T":13,"X":<m/s>,"Z":<rad/s>}` (20 Hz 재전송, 0.5 s 끊기면 정지) |
| 보드 → ROS | `/odom` + TF `odom → base_footprint` | `T:1001` 의 `odl`, `odr` (바퀴 누적 거리) |
| 보드 → ROS | `/imu/data` (`base_link`) | `T:1001` 의 `ax..az`, `gx..gz` (QMI8658C) |
| 보드 → ROS | `/battery` (BatteryState) | `T:1001` 의 `v` |

> 보드에 먼저 [firmware/dd_hat](../../firmware/README.md) 을 올려야 한다. 바퀴는 ST3215 버스 서보 2개.

## 1. Raspberry Pi 4 시리얼 설정 (Ubuntu 24.04)

HAT 을 40핀 헤더에 꽂으면 ESP32 UART 가 GPIO14/15 에 연결된다. Pi 4 는 이 핀이 기본으로 블루투스/mini-UART 라서 바꿔 준다.

```bash
# /boot/firmware/config.txt 맨 아래에 추가 -> GPIO14/15 = /dev/ttyAMA0 (PL011)
echo -e "enable_uart=1\ndtoverlay=disable-bt" | sudo tee -a /boot/firmware/config.txt
# 시리얼 콘솔 끄기: cmdline.txt 에서 console=serial0,115200 제거
sudo sed -i 's/console=serial0,115200 //' /boot/firmware/cmdline.txt
sudo usermod -aG dialout $USER
sudo apt install python3-serial
sudo reboot
```

GPIO 대신 보드의 **ESP32 USB-C 포트**를 Pi USB 에 연결해도 된다. 이 경우 `port:=/dev/ttyUSB0`.
(보드의 다른 USB-C 는 **LiDAR 용** CP2102 이다. 헷갈리지 않게 `ls -l /dev/serial/by-id/` 로 확인)

## 2. 라이다 장치 이름 고정 (udev)

```bash
sudo cp $(ros2 pkg prefix dd_base)/share/dd_base/udev/99-dd-robot.rules /etc/udev/rules.d/
sudo udevadm control --reload && sudo udevadm trigger
ls -l /dev/dd_lidar /dev/dd_base
```

라이다 방향 확인: `ros2 run dd_base ld_lidar` 를 켜고 RViz 에서 `/scan` 을 본다 (Fixed Frame `laser_link`).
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
ros2 run dd_teleop wasd_teleop

# 지도 저장
ros2 run nav2_map_server map_saver_cli -f ~/slam_ws/maps/<이름>/map
```

Pi 에는 Gazebo 를 설치하지 않아도 된다. 빌드는 필요한 패키지만:

```bash
rosdep install --from-paths src --ignore-src -r -y --skip-keys "ros_gz_sim ros_gz_bridge"
colcon build --symlink-install --packages-up-to dd_bringup
```
