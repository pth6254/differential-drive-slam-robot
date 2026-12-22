-- dd 차동구동로봇 실차용 Cartographer 2D SLAM 설정
-- 시뮬레이션용 dd_cartographer.lua 와 같고, 라이다 범위만 실제 LD19 / D500 (최대 12 m) 에 맞췄다.
-- 센서: 라이다(/scan) + 바퀴 오도메트리(/odom) + IMU(/imu/data)
--   회전 예측은 IMU, 직선 이동 예측은 오도메트리가 맡고, 스캔 매칭이 그 예측을 다듬는다.
--   그래서 벽이 많은 실내와 벽이 드문 실외를 같은 설정으로 쓴다.
include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,

  -- ===== 프레임 설정 =====
  map_frame = "map",                 -- Cartographer가 만드는 지도 좌표계
  tracking_frame = "base_link",      -- SLAM이 추적하는 기준점. IMU 가 달린 프레임이어야 한다 (dd.urdf)
  published_frame = "odom",          -- map -> odom TF를 발행
  odom_frame = "odom",
  provide_odom_frame = false,        -- odom -> base_footprint는 Gazebo DiffDrive가 이미 발행
  publish_frame_projected_to_2d = true,

  -- ===== 사용할 센서 =====
  use_odometry = true,               -- /odom 사용
  use_nav_sat = false,
  use_landmarks = false,
  num_laser_scans = 1,               -- /scan 1개
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 0,

  -- ===== 주기 =====
  lookup_transform_timeout_sec = 0.2,
  submap_publish_period_sec = 0.3,
  pose_publish_period_sec = 50e-3,   -- 20 Hz. 200 Hz (5e-3) 는 TF 를 받는 모든 노드의 CPU 를 쓴다
  trajectory_publish_period_sec = 30e-3,
  rangefinder_sampling_ratio = 1.,
  odometry_sampling_ratio = 1.,
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,
  landmarks_sampling_ratio = 1.,
}

MAP_BUILDER.use_trajectory_builder_2d = true

-- ===== 라이다 범위 (LD19 / D500: 0.03 ~ 12 m. 끝부분은 노이즈가 커서 10 m 까지만) =====
-- min_range 는 로봇 몸체나 케이블이 스캔에 잡히면 키운다
TRAJECTORY_BUILDER_2D.min_range = 0.15
TRAJECTORY_BUILDER_2D.max_range = 10.0
-- 아무것도 안 잡힌 방향은 5m 까지만 빈 공간으로 표시 (탁 트인 곳에서 지도가 과하게 비지 않게)
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 5.0

-- ===== IMU =====
-- 자이로로 스캔 사이의 회전을 예측하고, 중력 방향으로 스캔을 수평에 맞춘다.
-- (2D 에서는 가속도를 적분해 위치를 구하지 않는다. 직선 이동은 오도메트리가 기준)
TRAJECTORY_BUILDER_2D.use_imu_data = true

-- ===== 스캔 매칭 =====
-- 전수 탐색 매칭은 끈다. 특징(벽)이 드문 긴 도로에서 스캔만으로 맞추면 위치가 미끄러진다.
-- 대신 IMU + 오도메트리 예측에서 출발해 Ceres 매칭으로 다듬는다.
--   translation_weight: Cartographer 기본값(10). 40 으로 올리면 실내에서 오도메트리 오차를
--                       그대로 따라간다 (three_tables 주행 시험: 위치 오차 0.16 m -> 10 일 때 0.04 m).
--   rotation_weight   : 회전 예측은 IMU 라 믿을 만하므로 기본값(40)보다 높게.
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = false
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 10.
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 60.
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(0.1)

-- ===== 저장 지도에 이어 그리기 (robot.launch.py map:=<이름>) =====
-- 시작 위치를 알려 주므로 그 근처(7 m, 30도)에서만 옛 지도와 맞춘다. 지도 전체를 뒤지면 비슷한 복도에 잘못 붙을 수 있다.
POSE_GRAPH.global_constraint_search_after_n_seconds = 1e6

return options
