# dd_mission — 테이블 순회 미션 (가이드 실습 2~5)

## 실행 (가이드 6장 통합 시나리오의 dd 버전)

미션은 두 world 에서 돌릴 수 있다. `mission.launch.py` 는 실행 중인 Gazebo 의 world 이름을 읽어 테이블 좌표를
자동으로 고른다 (`world:=auto`, 기본). 그래서 bringup 을 먼저 띄워야 한다. 직접 정하려면 `world:=dd_outdoor`
또는 `world:=three_tables`. 테이블이 없는 world(`dd_world`, `dd_maze`)에서는 오류를 내고 끝난다.
UI 의 World 줄과 창 제목에 지금 설정의 world 가 나온다.

| world | 위치 추정 | 미션 설정 | 테이블 중심 (접근 yaw) |
|---|---|---|---|
| `dd_outdoor` (bringup 기본) | SLAM (Cartographer), 저장 지도 없음 | `mission.yaml` + `mission_outdoor.yaml` | T1 (4.0, 2.7, 90°), T2 (-4.0, 2.7, 90°), T3 (0.0, -2.7, -90°) |
| `three_tables` | 저장 지도 + AMCL | `mission.yaml` | T1 (1.5, 1.5, 90°), T2 (-1.5, 1.5, 90°), T3 (0.0, -2.0, -90°) |

실외 테이블은 `dd_gazebo/tools/make_outdoor_world.py` 의 `TABLES` 가 만든다 (Main St 길가, Home = 스폰 위치).
좌표를 바꾸면 `mission_outdoor.yaml` 도 같이 바꾼다.

```bash
cd ~/slam_ws && source install/setup.bash

# ---- 실외 (기본) ----
# 터미널 1: 시뮬레이터 + SLAM + Nav2. "Managed nodes are active" 가 나오면 준비 완료.
ros2 launch dd_bringup bringup.launch.py nav:=nav2 teleop:=false
# 터미널 2: 미션 노드 + 정밀 주차기 + 미션 UI (Qt). START 를 누르면 시작
ros2 launch dd_mission mission.launch.py

# ---- 실내 three_tables ----
# 터미널 1: 시뮬레이터 + 저장 지도(AMCL) + Nav2
ros2 launch dd_bringup bringup.launch.py world:=three_tables.sdf map:=three_tables nav:=nav2 teleop:=false
#   초기 위치는 스폰 위치(Home)로 자동 설정. 어긋나면 RViz '2D Pose Estimate' 로 다시 찍는다.
#   "Managed nodes are active" 가 두 번(localization, navigation) 나오면 준비 완료.
# 터미널 2
ros2 launch dd_mission mission.launch.py
#   track:=beginner  정밀 주차 초급 트랙 (정면 근접 정지)
#   parking:=false   주차기 없이 (그때는 mission.yaml 의 parking_mode 를 "skip" 으로)
```

## 미션 UI (실습 3)

| 버튼 (키) | 서비스 | 동작 |
|---|---|---|
| START (S) | `/mission/start` | 처음 테이블부터 시작. 진행 중에는 버튼이 비활성 |
| CANCEL (C) | `/mission/cancel` | Nav2 goal 취소 + `/cmd_vel` 0 (0.5 s 동안) -> IDLE |
| HOME (H) | `/mission/home` | 진행 중 goal 취소 후 바로 Home 으로 |
| 창 닫기 (Q / Esc) | - | launch 전체 종료. 미션 노드는 진행 중 goal 을 취소하고 끝난다 |

표시: 상태, 현재 테이블, 진행(완료/전체), 경과 시간, 남은 거리, 현재 위치, 주차 오차(실습 5), 메시지, 기록. 100 ms 마다 갱신.

UI 없이 (가이드 옵션 B 대신):
```bash
ros2 launch dd_mission mission.launch.py ui:=false
ros2 service call /mission/start  std_srvs/srv/Trigger
ros2 service call /mission/cancel std_srvs/srv/Trigger
ros2 service call /mission/home   std_srvs/srv/Trigger
```

UI 구조: rclpy executor 는 별도 스레드. ROS 콜백은 Qt signal 로 값만 넘기고(UI 스레드에서 처리),
버튼은 `executor.create_task()` 로 서비스 호출을 ROS 스레드에 넘긴다. Tk 의 `queue`/`after()` 역할을 Qt signal 이 한다.

## 상태 머신 (실습 2, 4)

```
IDLE -> NAV_TO_STANDBY -> PRECISION_PARKING -> UNDOCKING -> NAV_TO_STANDBY(다음 테이블) ... -> RETURNING_HOME -> DONE
                 | Nav2 ABORTED: 같은 목표 1회 재시도, 또 실패하면 RETURNING_HOME (끝나면 ERROR)
                 | stall / 주차 timeout / 주차 실패: FAILSAFE -> (UNDOCKING) -> RETURNING_HOME -> ERROR "SAFE RETURN COMPLETE"
RETURNING_HOME 실패 / timeout / stall -> 정지 -> ERROR (무한 재시도 없음)
```

| 전이 | 조건 |
|---|---|
| IDLE / DONE / ERROR -> NAV_TO_STANDBY | START (또는 `autostart: true`), seq_index = 0 |
| 진행 중 -> IDLE | CANCEL |
| 진행 중 -> RETURNING_HOME | HOME |
| NAV_TO_STANDBY -> PRECISION_PARKING | Nav2 SUCCEEDED -> `/park/start` 호출 |
| PRECISION_PARKING -> UNDOCKING | 주차 성공 -> `/park/undock` 호출 |
| UNDOCKING -> NAV_TO_STANDBY | 빠져나옴, seq_index += 1 |
| 진행 중 -> FAILSAFE | stall, 주차 timeout, 주차/undock 실패, 주차 서비스 없음 |
| NAV_TO_STANDBY -> RETURNING_HOME | Nav2 ABORTED 2회 (첫 시도 + 재시도) |
| RETURNING_HOME -> DONE / ERROR | Home 도착 (테이블을 다 못 돌았으면 ERROR) |

상태는 `/mission/state` (std_msgs/String, JSON) 로 10 Hz 발행한다. UI 가 이것을 읽는다.

```bash
ros2 topic echo /mission/state
```

## 설정 (`config/mission.yaml`)

- `sequence`: 방문 순서, 예) `[3, 1]`
- `table_N: [중심 x, 중심 y, 접근 yaw(deg)]`: 가이드의 `table_poses` 를 테이블마다 나눈 것
  (ROS 2 파라미터는 리스트 안의 리스트를 지원하지 않는다)
- standby = 테이블 중심 − (`table_half_depth` + `standby_offset`) × (cos yaw, sin yaw)

| | 중심 | 접근 yaw | standby |
|---|---|---|---|
| Table 1 | (1.5, 1.5) | 90° | (1.50, 0.75) |
| Table 2 | (-1.5, 1.5) | 90° | (-1.50, 0.75) |
| Table 3 | (0.0, -2.0) | -90° | (0.00, -1.25) |

## Failsafe (실습 4)

| 감지 | 기준 (mission.yaml) | 처리 |
|---|---|---|
| 진전 없음 (stall) | `progress_timeout` 10 s 동안 남은 거리 최소값이 `progress_distance` 0.05 m 만큼 안 줄고, 위치도 `progress_move` 0.5 m 를 못 벗어남 | FAILSAFE |
| 주차 timeout | `/park/start` 응답이 `parking_timeout` 40 s 안에 없음 | FAILSAFE |
| undock timeout | `/park/undock` 응답이 `undock_timeout` 20 s 안에 없음 | FAILSAFE |
| goal 응답 없음 | `goal_response_timeout` 5 s, `max_goal_resends` 3 번 다시 보내도 없음 | Nav2 실패로 처리 |
| Home 복귀 timeout / stall | `home_timeout` 90 s 또는 진전 없음 | 정지 -> ERROR (재시도 없음) |

FAILSAFE 순서: ① 감지/로그 -> ② Nav2 goal 취소 -> ③ `/cmd_vel` 0 을 `stop_burst` 5 번 (10 Hz)
-> ④ 주차기 해제 (`/park/cancel`, 주차 중이었으면 `/park/undock`) -> ⑤ Home 으로 NavigateToPose
-> ⑥ 도착하면 `SAFE RETURN COMPLETE` (상태는 ERROR, UI 배지는 'SAFE RETURN COMPLETE').

## 정밀 주차 (실습 5, `parking_controller`)

```bash
ros2 run dd_mission parking_controller --ros-args --params-file config/parking.yaml   # 단독 실행
ros2 service call /park/start  dd_interfaces/srv/Park "{table_id: 1}"
ros2 service call /park/undock std_srvs/srv/Trigger
ros2 service call /park/cancel std_srvs/srv/Trigger
ros2 topic echo /park/status
```

평소에는 `/cmd_vel` 을 전혀 보내지 않는다. 시작 전에 Nav2(velocity_smoother, collision_monitor) 의
`/cmd_vel` 이 0.6 s 조용해질 때까지 기다린다 (두 노드가 동시에 명령하는 충돌 방지).
끝나면(성공/실패/취소) Twist 0 을 한 번 보내고 발행을 멈춘다.

**목표 정의 (dd 로봇에 맞춤)**: 가이드 예시는 '라이다 중심 ~ 면 15 cm' 지만 dd 는 라이다가 몸체 중심선 위
(base_footprint 앞 0.25 m) 에 있고 반폭이 0.20 m 라 그대로 쓰면 테이블에 박힌다.
그래서 **로봇 옆면(바퀴 바깥) ~ 테이블 면 = 15 cm**, 차체는 면과 평행.

측정: LiDAR 점 -> base_footprint 좌표 -> ROI (정면: x>0.1, |y|<0.35 / 왼쪽: y>0.05, |x|<0.45)
-> PCA 직선 피팅 + 이상점(3 cm) 제거 2회 -> 면까지 수직 거리와 각도.

| 트랙 | 순서 |
|---|---|
| expert (기본) | FRONT_ALIGN (정면 면에 수직) -> FRONT_APPROACH (중심~면 0.352 m) -> TURN (오른쪽 90°, odom) -> SIDE_ALIGN (옆 면과 평행) -> 필요하면 보정 (15° 틀기 -> 전/후진 -> 되돌리기) -> HOLD (±2 cm, ±2°, 1.5 s) |
| beginner | 정면 근접: 앞면 ~ 면 15 cm 에서 정지 (각도는 안 맞춤) |

- **회전 여유**: 실제 충돌 모양(몸체+라이다 0.56x0.32, 바퀴 ±0.20) 의 모서리 반경은 0.32 m.
  중심~면 0.352 m 에서 제자리 회전하면 모서리가 3 cm 떨어져 지나간다. 그래서 회전 뒤 간격이 바로 15 cm 근처.
- **하드 스톱**: 몸체 ~ 장애물 2 cm 미만이면 정지 (앞이면 살짝 후진). 보정 이동 중이면 그 보정만 중단하고 되돌린다. 4 번이면 실패.
- **undock**: 테이블에 15 cm 붙은 자리에서는 footprint 가 inflation 안이라 Nav2 가 출발 경로를 못 만든다.
  가까운 면(정면/왼쪽 옆, 각도 60° 이내만)을 골라 다시 정렬한 뒤
  - 옆 면(평행 주차 상태): 오른쪽 90° 회전(테이블을 등짐) -> 중심~면 0.45 m 까지 전진
  - 정면 면(주차 도중 취소 등): 중심~면 0.45 m 까지 후진
  - 왼쪽으로 돌면 라이다가 달린 앞 모서리(반경 0.32 m)가 면에 1~2 cm 까지 붙는다. 오른쪽이면 뒤 모서리(0.30 m)라 여유 4~5 cm.
- **충돌 모양**은 앞뒤가 다르다 (앞 0.28 m 는 라이다 포함, 뒤 0.25 m). 대칭으로 두면 뒤 모서리 여유를 실제보다 3 cm 작게 본다.
- 결과는 `~/.ros/dd_parking_log.csv` 에 한 줄씩 쌓인다 (가이드 '정량 검증': 합격률/히스토그램).

## 구현 메모

- `send_goal_async()` + `get_result_async()` 만 사용, `MultiThreadedExecutor`.
  상태 전이는 10 Hz `tick()` 한 곳에서만 하고, action 콜백은 결과를 기록만 한다. 둘은 lock 으로 보호.
- **goal 응답 timeout (5 s)**: 노드가 막 뜬 직후 Nav2 의 goal 응답이 사라지는 일이 실제로 있었다
  (bt_navigator "Failed to send goal response"). 응답이 없으면 다시 보내고, 늦게 온 옛 응답은 취소한다.
- 서버 대기 timeout (30 s): `navigate_to_pose` 가 없으면 ERROR 로 끝난다 (멈춰 있지 않음).
- Nav2 의 도착 허용 오차는 `xy 0.08 m`, `yaw 0.15 rad`. standby 는 실제로 6~10 cm 안에 도착한다.
  나머지(옆면~면 15 cm, 평행 ±2°)는 실습 5 의 정밀 주차가 맡는다.
- 주차기 서비스 future 는 콜백 대신 tick 에서 `done()` 으로 확인한다. 취소/timeout 때는 future 를 버리고
  `/park/cancel` 을 부른다 (늦게 온 응답은 무시됨).
