-- dd 로봇 실외용 Cartographer 설정
-- 기본 설정(dd_cartographer.lua)을 그대로 불러온 뒤, 실외에 맞는 값만 덮어쓴다.
include "dd_cartographer.lua"

-- 실외용 라이다(30m)에 맞춤. launch 의 lidar_max:=30 과 같이 써야 한다.
TRAJECTORY_BUILDER_2D.max_range = 30.0
-- 아무것도 안 잡힌 방향은 5m 까지만 빈 공간으로 표시 (탁 트인 곳에서 지도가 과하게 비지 않게)
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 5.0
-- 넓은 공간: 서브맵 하나에 더 많은 스캔을 모은다
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 120

-- 실외는 특징(벽)이 드물어 스캔만으로 맞추면 긴 도로에서 위치가 미끄러진다.
-- 전수 탐색 매칭을 끄고, 오도메트리 예측에서 크게 벗어나지 않게 가중치를 높인다.
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = false
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 40.
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 60.

return options
