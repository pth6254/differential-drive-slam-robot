# dd_gazebo/models

실외 world(`worlds/dd_outdoor.sdf`)가 쓰는 3D 모델.

- `dd_terrain/` : 지형, 도로, 텍스처. `tools/make_outdoor_assets.py` 가 생성.
- 그 외 폴더 : Gazebo Fuel(https://app.gazebosim.org/OpenRobotics)의 Open Robotics 공개 모델을
  `tools/import_fuel_models.py` 로 복사하고 재질만 새 Gazebo용(PBR)으로 바꾼 것.
  원작자와 라이선스는 각 폴더의 `model.config` 참고.

world 배치를 바꾸려면 `tools/make_outdoor_world.py` 의 좌표를 고치고 다시 실행:

    python3 tools/make_outdoor_world.py worlds/dd_outdoor.sdf
