#!/usr/bin/env python3
"""실외 오픈월드 dd_outdoor.sdf 를 생성한다.

사용법:  python3 make_outdoor_world.py <dd_gazebo/worlds/dd_outdoor.sdf>

마을 배치를 바꾸고 싶으면 아래 OBJECTS / 나무 목록의 좌표만 고치고 다시 실행하면 된다.
좌표: x=동(+)/서(-), y=북(+)/남(-), 단위 m. 건물은 yaw=0 일 때 정면이 남쪽(-y)을 본다.
도로와 바닥(잔디/아스팔트)은 make_outdoor_assets.py 가 만든다.

미션용 테이블 3개와 Home 표시도 넣는다 (TABLES). 좌표를 바꾸면 dd_mission/config/mission_outdoor.yaml 의
table_N 도 같이 바꿔야 한다. 테이블 모양은 three_tables world 와 같다 (make_three_tables_world.py).
"""
import math
import os
import sys

import numpy as np

from make_three_tables_world import home_marker, table_model

PI = math.pi
N, S, E, W = 0.0, PI, PI / 2, -PI / 2      # 건물 정면이 남/북/동/서를 보게 하는 yaw
FLAT_X, FLAT_Y = 66.0, 60.0               # make_outdoor_assets.py 와 같은 값

# (모델, x, y, yaw)
OBJECTS = [
    # ---- Main St 남쪽: 주택가 + 상점가 (정면이 북쪽 도로를 봄) ----
    ('house_1', -6, -14, S), ('house_2', 12, -13, S),
    ('law_office', -29, -9, S), ('salon', -38.5, -9, S), ('thrift_shop', -47.5, -9, S),
    ('fast_food', -34, -29, E),
    ('post_office', 41, -24, S),
    # ---- 북쪽 ----
    ('house_3', -14, 39, N), ('grocery_store', 10, 47, S), ('apartment', 47, 48, N),
    ('gas_station', 42, 26, N),
    ('water_tower', -52, 42, 0),
    # ---- 공원 (도로로 둘러싸인 블록 안) ----
    ('fountain_large', 2, 15, 0), ('playground', -10, 20, 0),
    ('lamp_post', -4.5, 10.5, S), ('lamp_post', 8.5, 10.5, S),
    ('lamp_post', -4.5, 19.5, N), ('lamp_post', 8.5, 19.5, N),
    # ---- 가로등: Main St 양쪽 ----
    *[('lamp_post', x, 4.2, N) for x in (-50, -35, -8, 12, 52)],
    *[('lamp_post', x, -4.2, S) for x in (-42, -26, 2, 20, 30)],
    *[('lamp_post', x, 34.2, N) for x in (-8, 12)],
    # ---- 길가 소품 ----
    ('fire_hydrant', -15.5, -4.3, 0), ('fire_hydrant', 21, 4.3, 0), ('fire_hydrant', -24.5, 26, 0),
    ('mailbox', 2.5, -5, S), ('mailbox', 18, -5, S), ('mailbox', -6, 34.5, 0),
    ('stop_sign', -16.2, -3.8, 0), ('stop_sign', -23.8, 3.8, S), ('stop_sign', 21.2, 3.8, E),
    ('stop_sign', -16.2, 26.2, W),
    ('dumpster', 52.5, -22, 0), ('dumpster', -44, -19, E), ('dumpster', 29, 44, E),
    # ---- 주차된 차 ----
    ('hatchback_blue', -9, -2.0, 0), ('pickup', 14, -1.9, 0), ('hatchback_red', -33, 2.0, 0),
    ('suv', 5, 28.1, 0), ('bus', -18.4, 14, 0),
    ('hatchback', 35, -14, E), ('suv', 40, -14, E), ('hatchback_red', 47, -9.5, E),
    ('hatchback_blue', 46.5, 14, E), ('pickup', 40.2, 11, E),
    # ---- 도로 끝: 공사 구간 / 차단벽 (맵의 끝) ----
    ('jersey_barrier', 56, -2, E), ('jersey_barrier', 56, 2, E),
    ('construction_cone', 50, -1.2, 0), ('construction_cone', 51.5, 0.3, 0),
    ('construction_cone', 50, 1.5, 0), ('construction_barrel', 53.5, 2.3, 0),
    ('construction_barrel', 53.5, -2.3, 0),
    ('jersey_barrier', -56, -2, E), ('jersey_barrier', -56, 2, E),
    ('construction_cone', -53.5, 0, 0),
    ('jersey_barrier', -20, -38.5, 0), ('construction_barrel', -22.3, -36.5, 0),
    ('construction_barrel', -17.7, -36.5, 0),
]

# 미션용 테이블: (번호, 중심 x, y, 색, 주차 면). Home = 스폰 위치 (0, 0), Main St 한가운데.
# Main St 는 y -3 ~ 3 (폭 6 m). 테이블은 길가에 붙여 두고, 주차 면이 도로 쪽을 본다.
#   Table 1 ( 4.0,  2.7)  주차 면 = 남쪽 면 (y =  2.4)  -> 로봇은 +y(90°) 를 보고 접근
#   Table 2 (-4.0,  2.7)  주차 면 = 남쪽 면 (y =  2.4)
#   Table 3 ( 0.0, -2.7)  주차 면 = 북쪽 면 (y = -2.4)  -> 로봇은 -y(-90°) 를 보고 접근
TABLES = [
    (1, 4.0, 2.7, (0.55, 0.25, 0.70), 'south'),
    (2, -4.0, 2.7, (0.20, 0.60, 0.25), 'south'),
    (3, 0.0, -2.7, (0.95, 0.50, 0.10), 'north'),
]

OAKS = [(-12, 8.5), (15, 8), (16, 23), (-2, 25), (9, 25.5),            # 공원
        (3, -27), (22, -25), (28, -10), (-17, -22), (-52, -24),        # 남쪽
        (-8, 47), (33, 37), (-30, 35), (57, -30), (0, -42), (30, -40)]

rng = np.random.default_rng(3)


def forest(x0, x1, y0, y1, count, keep_out):
    """사각 영역 안에 소나무를 무작위로 심는다. keep_out: 비워 둘 사각형들."""
    out, tries = [], 0
    while len(out) < count and tries < 5000:
        tries += 1
        x, y = rng.uniform(x0, x1), rng.uniform(y0, y1)
        if any(a <= x <= b and c <= y <= d for a, b, c, d in keep_out):
            continue
        if any(math.hypot(x - px, y - py) < 3.2 for _, px, py, _ in out):
            continue
        kind = rng.choice(['pine_tree_large', 'pine_tree_mid', 'pine_tree'], p=[0.5, 0.35, 0.15])
        out.append((kind, round(x, 1), round(y, 1), round(rng.uniform(0, 2 * PI), 2)))
    return out


PINES = (
    # 서쪽 숲: 흙길(-53..-23, y=20 / x=-52, y 19..37)과 급수탑 주변은 비운다
    forest(-63, -26, 5, 57, 55, [(-55, -22, 17.5, 22.5), (-54.5, -49.5, 17, 38.5), (-57, -47, 37, 47),
                                 (-56, -27, 0, 6.5)])
    # 남쪽 가장자리 숲
    + forest(-63, 63, -57, -44, 40, [(-24, -16, -57, -40)])
    # 동쪽 가장자리
    + forest(58, 64, -40, 30, 10, [])
)


def hill_trees(count=220):
    """맵 바깥 언덕 위에 배경용 나무(충돌 없음)를 심는다. 높이는 지형 데이터에서 읽는다."""
    here = os.path.dirname(os.path.abspath(__file__))
    d = np.load(os.path.join(here, '..', 'models', 'dd_terrain', 'meshes', 'terrain_height.npz'))
    xs, z = d['xs'], d['z']
    out = []
    while len(out) < count:
        x, y = rng.uniform(-200, 200, 2)
        d = math.hypot(max(abs(x) - FLAT_X, 0), max(abs(y) - FLAT_Y, 0))
        if d < 4 or rng.random() > math.exp(-d / 70):  # 평지 안쪽 제외, 마을에 가까울수록 많이
            continue
        i, j = np.abs(xs - y).argmin(), np.abs(xs - x).argmin()
        out.append(('pine_tree_far', round(x, 1), round(y, 1), round(rng.uniform(0, 2 * PI), 2),
                    round(float(z[i, j]) - 0.3, 2)))
    return out


def include(i, model, x, y, yaw, z=0.0):
    return (f'    <include><uri>model://{model}</uri><name>{model}_{i}</name><static>true</static>'
            f'<pose>{x} {y} {z} 0 0 {yaw:.4f}</pose></include>\n')


def surface(name, mesh, tex, rough=0.95):
    return f'''        <visual name="{name}">
          <geometry><mesh><uri>model://dd_terrain/meshes/{mesh}.obj</uri></mesh></geometry>
          <material><diffuse>1 1 1 1</diffuse><specular>0.05 0.05 0.05 1</specular>
            <pbr><metal><albedo_map>model://dd_terrain/materials/textures/{tex}.png</albedo_map>
              <roughness>{rough}</roughness><metalness>0.0</metalness></metal></pbr></material>
        </visual>
'''


def wall(name, x, y, sx, sy):
    return (f'        <collision name="{name}"><pose>{x} {y} 1 0 0 0</pose>'
            f'<geometry><box><size>{sx} {sy} 2</size></box></geometry></collision>\n')


def main():
    bx, by = FLAT_X - 3, FLAT_Y - 3
    sdf = f'''<?xml version="1.0"?>
<!-- dd_outdoor: 실외 오픈월드 (작은 마을 + 공원 + 숲 + 언덕)
     이 파일은 tools/make_outdoor_world.py 가 만든다. 직접 고치지 말고 스크립트를 고쳐 다시 생성. -->
<sdf version="1.9">
  <world name="dd_outdoor">

    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <!-- 하늘, 그림자, 밝은 야외 주변광 -->
    <scene>
      <ambient>0.55 0.57 0.62 1</ambient>
      <background>0.53 0.70 0.90 1</background>
      <shadows>true</shadows>
      <grid>false</grid>
      <sky></sky>
    </scene>

    <!-- 오후의 해: 비스듬히 비춰 그림자가 길게 생긴다 -->
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 100 0 0 0</pose>
      <diffuse>1.0 0.96 0.88 1</diffuse>
      <specular>0.3 0.3 0.3 1</specular>
      <direction>-0.45 0.35 -0.82</direction>
    </light>

    <!-- 바닥: 충돌은 평면 하나, 보이는 것은 지형/도로 메시 -->
    <model name="ground">
      <static>true</static>
      <link name="link">
        <collision name="plane">
          <geometry><plane><normal>0 0 1</normal><size>600 600</size></plane></geometry>
        </collision>
        <!-- 맵 경계: 보이지 않는 벽 (언덕이 시작되는 곳) -->
{wall('wall_n', 0, by, 2 * bx, 0.5)}{wall('wall_s', 0, -by, 2 * bx, 0.5)}{wall('wall_e', bx, 0, 0.5, 2 * by)}{wall('wall_w', -bx, 0, 0.5, 2 * by)}{surface('terrain', 'terrain', 'grass', 1.0)}{surface('roads', 'roads', 'road', 0.9)}{surface('asphalt', 'asphalt', 'asphalt', 0.9)}{surface('pavers', 'pavers', 'pavers', 0.8)}{surface('dirt', 'dirt', 'dirt', 1.0)}      </link>
    </model>

'''
    items = OBJECTS + [('oak_tree', x, y, round(rng.uniform(0, 2 * PI), 2)) for x, y in OAKS] + PINES
    items += hill_trees()
    for i, item in enumerate(items):
        sdf += include(i, *item)
    sdf += home_marker() + ''.join(table_model(*t) for t in TABLES) + '\n'
    sdf += '\n  </world>\n</sdf>\n'
    open(sys.argv[1], 'w', encoding='utf-8').write(sdf)
    print(f'{sys.argv[1]}: 모델 {len(items)}개 (소나무 {len(PINES)}, 참나무 {len(OAKS)})')


if __name__ == '__main__':
    main()
