# three_tables 지도 (실습 1)

world: `dd_gazebo/worlds/three_tables.sdf` (생성기 `dd_gazebo/tools/make_three_tables_world.py`)

## 좌표 (world = map, Home 에서 SLAM 을 시작했으므로 두 좌표계가 같다)

| 이름 | 중심 (x, y) | 색 | 주차 면 | 면 위치 | 접근 방향 (로봇 yaw) |
|---|---|---|---|---|---|
| Home | (0, 0) | 빨간 원판 | - | - | 0° (+x) 로 스폰 |
| Table 1 | (1.5, 1.5) | 보라, 윗면 "1" | 남쪽 | y = 1.2 | +90° (북쪽을 봄) |
| Table 2 | (-1.5, 1.5) | 초록, 윗면 "2" | 남쪽 | y = 1.2 | +90° |
| Table 3 | (0.0, -2.0) | 주황, 윗면 "3" | 북쪽 | y = -1.7 | -90° (남쪽을 봄) |

- 테이블: 0.6 x 0.6 x 0.4 m 속이 찬 상자. 주차 면에는 흰 띠가 있다.
- 방: 안쪽 x -3.5 ~ 3.5, y -3.5 ~ 3.0 m, 벽 높이 0.5 m.
- 각 주차 면 앞 1.0 m 이상은 비어 있다 (가이드 1.1 배치 조건).

## Standby Pose 계산 (실습 2)

standby = 주차 면에서 `standby_offset`(0.45 m) 만큼 떨어진 곳 = **로봇 중심(base_footprint)** 위치.

| | 주차 면 | standby (x, y, yaw) |
|---|---|---|
| Table 1 | y = 1.2 | (1.5, 0.75, 90°) |
| Table 2 | y = 1.2 | (-1.5, 0.75, 90°) |
| Table 3 | y = -1.7 | (0.0, -1.25, -90°) |

주의: dd 로봇은 몸체 앞 끝이 중심에서 0.25 m 앞에 있다. standby 에서 몸체 앞 끝과 주차 면 사이는 약 0.2 m.

## 다시 만들 때

```bash
ros2 launch dd_bringup bringup.launch.py world:=three_tables.sdf
# 조종 창에서 W/A/S/D 로 테이블 네 면과 벽을 모두 보이게 천천히 돈다
ros2 run nav2_map_server map_saver_cli -f ~/slam_ws/maps/three_tables/map \
  --ros-args -p use_sim_time:=true -p save_map_timeout:=10.0
```
Cartographer 를 끄기 전에 저장해야 한다 ("Map saved successfully" 확인 후 종료).
