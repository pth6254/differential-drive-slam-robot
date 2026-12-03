#!/usr/bin/env python3
"""실습 1: 3-테이블 world 생성기 -> worlds/three_tables.sdf

    python3 tools/make_three_tables_world.py

테이블 좌표, 색, 주차 면을 바꾸려면 아래 TABLES 만 고치고 다시 실행한다.

좌표계 (world = map, 로봇 스폰 = Home (0, 0, 0), 로봇은 +x 를 바라보고 시작)
  Table 1 (1.5,  1.5)  보라  주차 면 = 남쪽 면 (y = 1.2)   -> 로봇은 +y(90°) 를 보고 접근
  Table 2 (-1.5, 1.5)  초록  주차 면 = 남쪽 면 (y = 1.2)   -> 로봇은 +y(90°) 를 보고 접근
  Table 3 (0.0, -2.0)  주황  주차 면 = 북쪽 면 (y = -1.7)  -> 로봇은 -y(-90°) 를 보고 접근
테이블은 0.6 x 0.6 x 0.4 m '속이 찬 상자'. 라이다 평면(높이 약 0.235 m)에 면 전체가 잡혀야
2-Point 평행 주차(실습 5)가 가능하다. 다리만 있는 테이블이면 점 4개만 보인다.
"""
import os

TABLE = (0.6, 0.6, 0.4)
TABLES = [
    # 번호, 중심 x, y, 색(RGB), 주차 면('south' / 'north')
    (1, 1.5, 1.5, (0.55, 0.25, 0.70), 'south'),
    (2, -1.5, 1.5, (0.20, 0.60, 0.25), 'south'),
    (3, 0.0, -2.0, (0.95, 0.50, 0.10), 'north'),
]
ROOM = (-3.5, 3.5, -3.5, 3.0)    # x_min, x_max, y_min, y_max (벽 안쪽)
WALL_H, WALL_T = 0.5, 0.1

# 7-세그먼트 숫자 (a 위, b 오른쪽 위, c 오른쪽 아래, d 아래, e 왼쪽 아래, f 왼쪽 위, g 가운데)
SEG = {1: 'bc', 2: 'abged', 3: 'abgcd'}


def mat(rgb, emissive=False):
    c = '%.2f %.2f %.2f 1' % rgb
    e = f'<emissive>{c}</emissive>' if emissive else ''
    return f'<material><ambient>{c}</ambient><diffuse>{c}</diffuse>{e}</material>'


def box(name, pose, size, rgb, collide=True, emissive=False):
    p = ' '.join('%.3f' % v for v in pose)
    s = ' '.join('%.3f' % v for v in size)
    out = f'<visual name="{name}_v"><pose>{p}</pose><geometry><box><size>{s}</size></box></geometry>{mat(rgb, emissive)}</visual>'
    if collide:
        out += f'<collision name="{name}_c"><pose>{p}</pose><geometry><box><size>{s}</size></box></geometry></collision>'
    return out


def digit(n, z, face):
    """윗면에 숫자를 그린다 (보이기만, 충돌 없음). 접근하는 로봇 쪽에서 똑바로 읽히게 돌린다."""
    w, h, t = 0.18, 0.30, 0.04
    segs = {
        'a': (0, h / 2, w, t), 'd': (0, -h / 2, w, t), 'g': (0, 0, w, t),
        'b': (w / 2, h / 4, t, h / 2), 'c': (w / 2, -h / 4, t, h / 2),
        'e': (-w / 2, -h / 4, t, h / 2), 'f': (-w / 2, h / 4, t, h / 2),
    }
    flip = -1 if face == 'north' else 1   # 북쪽에서 보면 180° 돌려 그린다
    out = ''
    for k in SEG[n]:
        x, y, sx, sy = segs[k]
        out += box(f'seg_{k}', (flip * x, flip * y, z, 0, 0, 0), (sx, sy, 0.004), (0.97, 0.97, 0.97),
                   collide=False, emissive=True)
    return out


def face_stripe(face, rgb):
    """주차 면에 흰 띠 (어느 면이 주차 면인지 눈으로 보이게). 0.3 mm 두께라 라이다 거리에는 영향 없음."""
    tx, ty, tz = TABLE
    sgn = -1 if face == 'south' else 1
    return box('park_face', (0, sgn * (ty / 2 + 0.0015), tz * 0.75, 0, 0, 0), (tx * 0.9, 0.003, 0.06),
               (1, 1, 1), collide=False, emissive=True)


def table_model(n, x, y, rgb, face):
    tx, ty, tz = TABLE
    body = box('body', (0, 0, tz / 2, 0, 0, 0), TABLE, rgb)
    return f'''
    <!-- Table {n}: 중심 ({x}, {y}), 주차 면 = {"남쪽" if face == "south" else "북쪽"} -->
    <model name="table_{n}">
      <static>true</static><pose>{x} {y} 0 0 0 0</pose>
      <link name="link">{body}{digit(n, tz + 0.002, face)}{face_stripe(face, rgb)}</link>
    </model>'''


def walls():
    x0, x1, y0, y1 = ROOM
    cx, cy, lx, ly = (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0
    g = (0.75, 0.75, 0.78)
    out = ''
    out += box('north', (cx, y1 + WALL_T / 2, WALL_H / 2, 0, 0, 0), (lx + 2 * WALL_T, WALL_T, WALL_H), g)
    out += box('south', (cx, y0 - WALL_T / 2, WALL_H / 2, 0, 0, 0), (lx + 2 * WALL_T, WALL_T, WALL_H), g)
    out += box('east', (x1 + WALL_T / 2, cy, WALL_H / 2, 0, 0, 0), (WALL_T, ly, WALL_H), g)
    out += box('west', (x0 - WALL_T / 2, cy, WALL_H / 2, 0, 0, 0), (WALL_T, ly, WALL_H), g)
    return f'<model name="walls"><static>true</static><link name="link">{out}</link></model>'


def home_marker():
    """Home (0,0) 표시: 빨간 원판 + 흰 화살표(+x, 시작 방향). 보이기만 하고 충돌 없음."""
    return f'''
    <model name="home_marker">
      <static>true</static><pose>0 0 0.001 0 0 0</pose>
      <link name="link">
        <visual name="disk"><geometry><cylinder><radius>0.2</radius><length>0.002</length></cylinder></geometry>{mat((0.85, 0.1, 0.1))}</visual>
        {box('arrow', (0.08, 0, 0.0015, 0, 0, 0), (0.2, 0.03, 0.002), (1, 1, 1), collide=False)}
      </link>
    </model>'''


def main():
    tables = ''.join(table_model(*t) for t in TABLES)
    sdf = f'''<?xml version="1.0"?>
<!-- 실습 1: 3-테이블 world. tools/make_three_tables_world.py 로 생성 (직접 고치지 말고 스크립트를 고칠 것)
     Home (0,0) 에서 스폰. 방 안쪽 x {ROOM[0]}~{ROOM[1]}, y {ROOM[2]}~{ROOM[3]} m.
     Table 1 (1.5, 1.5)  보라  주차 면: 남쪽 (y=1.2)
     Table 2 (-1.5, 1.5) 초록  주차 면: 남쪽 (y=1.2)
     Table 3 (0.0, -2.0) 주황  주차 면: 북쪽 (y=-1.7)
     테이블 0.6x0.6x0.4 m 속이 찬 상자, 윗면에 숫자, 주차 면에 흰 띠. -->
<sdf version="1.9">
  <world name="three_tables">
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

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.85 0.85 0.85 1</diffuse>
      <direction>-0.4 0.2 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry></collision>
        <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>{mat((0.82, 0.82, 0.80))}</visual>
      </link>
    </model>

    {walls()}
    {home_marker()}
    {tables}
  </world>
</sdf>
'''
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'worlds', 'three_tables.sdf')
    open(out, 'w').write(sdf)
    print('생성:', os.path.normpath(out))


if __name__ == '__main__':
    main()
