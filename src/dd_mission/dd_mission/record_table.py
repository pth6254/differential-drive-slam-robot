"""실제 차 미션 위치 저장: 차를 그 자리에 세우고 실행하면 지금 위치를 파일에 적는다.

    ros2 run dd_mission record_table home      # 출발 / 복귀 자리
    ros2 run dd_mission record_table 1         # 테이블 1: 면을 정면으로 보고 약 0.4 m 앞에 세운다
    ros2 run dd_mission record_table 2 --file ~/office.yaml
    ros2 run dd_mission record_table 1 --dock         # 정위치 (mission.launch.py track:=teach). 정확히 그 자리로 돌아온다
    ros2 run dd_mission record_table 1 --scan-only    # 주변 모양만 저장 (지도 없이 정위치만 시험할 때)

--dock 은 지금 라이다에 보이는 주변 모양도 ~/dd_docks 에 저장한다. 자율주행은 DOCK_BACK 만큼 뒤까지만 가고,
나머지는 주차기가 주변 모양을 맞춰 들어간다. 저장할 때 사람은 1 m 이상 떨어지고 뒤로 0.4 m 는 비워 둔다.

먼저 robot.launch.py 를 띄워 map 좌표가 나와야 한다. 좌표는 지도 기준이라, 미션도 같은 지도(map:=<이름>)에서 돌린다.
저장된 번호 전부를 번호 순서로 방문한다. 순서를 바꾸려면 파일의 sequence 를 고친다.
"""
import argparse
import math
import os
import sys
import time

import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

DOCK_BACK = 0.25     # --dock: 자율주행 도착 위치는 가르친 자리에서 이만큼 뒤
STANDBY = 0.40       # mission_real.yaml 의 table_half_depth + standby_offset


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def read_pose(node, tf, samples=20, timeout=15.0):
    """map -> base_footprint 를 여러 번 읽어 평균. 움직이는 중이면 None."""
    got, end = [], time.monotonic() + timeout
    while len(got) < samples and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
        try:
            t = tf.lookup_transform('map', 'base_footprint', Time()).transform
        except Exception:  # noqa: BLE001
            continue
        got.append((t.translation.x, t.translation.y, yaw_of(t.rotation)))
        time.sleep(0.05)
    if len(got) < samples:
        sys.exit('map 좌표를 읽지 못했습니다. robot.launch.py (SLAM 또는 map:=<이름>) 가 떠 있는지 확인하세요.')
    if max(math.hypot(p[0] - got[0][0], p[1] - got[0][1]) for p in got) > 0.03:
        sys.exit('차가 움직이고 있습니다. 멈춘 뒤 다시 실행하세요.')
    n = len(got)
    return (sum(p[0] for p in got) / n, sum(p[1] for p in got) / n,
            math.atan2(sum(math.sin(p[2]) for p in got), sum(math.cos(p[2]) for p in got)))


def front_distance(scan):
    """정면 ±5° 의 중간값 거리 (라이다 기준). 없으면 None."""
    r = sorted(x for i, x in enumerate(scan.ranges)
               if abs(scan.angle_min + i * scan.angle_increment) < math.radians(5)
               and scan.range_min < x < scan.range_max)
    return r[len(r) // 2] if r else None


def save_dock(node, tf, scans, path, count=15, timeout=10.0):
    """스캔 count 개의 중간값을 base_footprint 좌표 점들로 저장한다. 점 개수를 돌려준다."""
    scans.clear()
    end, t = time.monotonic() + timeout, None
    while (len(scans) < count or t is None) and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
        if scans and t is None:
            try:
                t = tf.lookup_transform('base_footprint', scans[-1].header.frame_id, Time()).transform
            except Exception:  # noqa: BLE001
                pass
    if len(scans) < count or t is None:
        sys.exit('라이다 (/scan) 또는 라이다 위치 (TF) 를 읽지 못했습니다. robot.launch.py 가 떠 있는지 확인하세요.')
    s = scans[-1]
    r = np.array([x.ranges for x in scans[-count:]], float)
    r[~np.isfinite(r)] = np.nan
    ok = np.isfinite(r).sum(axis=0) > count / 2
    d = np.nanmedian(r[:, ok], axis=0)
    a = (s.angle_min + np.arange(r.shape[1]) * s.angle_increment)[ok] + yaw_of(t.rotation)
    pts = np.stack([t.translation.x + d * np.cos(a), t.translation.y + d * np.sin(a)], axis=1)
    near = int((np.hypot(pts[:, 0], pts[:, 1]) < 3.0).sum())
    if near < 80:
        sys.exit(f'3 m 안에 보이는 것이 너무 적습니다 ({near}점). 벽이나 가구가 더 가까운 자리를 쓰세요.')
    os.makedirs(os.path.dirname(path), exist_ok=True)
    np.savez(path, points=pts)
    return near


def main():
    ap = argparse.ArgumentParser(description='실제 차 미션 위치 저장')
    ap.add_argument('name', help='home 또는 테이블 번호 (1, 2, ...)')
    ap.add_argument('--file', default='~/dd_tables.yaml')
    ap.add_argument('--dock', action='store_true', help='주변 모양도 저장 (정위치, track:=teach)')
    ap.add_argument('--scan-only', action='store_true', help='주변 모양만 저장 (지도 없이 시험)')
    ap.add_argument('--dock-dir', default='~/dd_docks')
    args = ap.parse_args(remove_ros_args(sys.argv)[1:])
    if args.name != 'home' and not (args.name.isdigit() and int(args.name) > 0):
        ap.error('이름은 home 또는 1 이상의 번호')
    if args.name == 'home' and (args.dock or args.scan_only):
        ap.error('--dock 은 번호에만 쓸 수 있습니다')
    path = os.path.expanduser(args.file)
    dock_path = os.path.join(os.path.expanduser(args.dock_dir), f'dock_{args.name}.npz')

    rclpy.init()
    node = Node('record_table')
    tf = Buffer()
    listener = TransformListener(tf, node)  # noqa: F841
    scans = []
    node.create_subscription(LaserScan, 'scan', scans.append, 10)
    try:
        if not args.scan_only:
            x, y, yaw = read_pose(node, tf)
        if args.dock or args.scan_only:
            near = save_dock(node, tf, scans, dock_path)
            print(f'주변 모양 저장: {near}점 -> {dock_path}')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    if args.scan_only:
        return
    ahead = STANDBY - (DOCK_BACK if args.dock else 0.0)

    data = {}
    if os.path.isfile(path):
        with open(path, encoding='utf-8') as f:
            data = yaml.safe_load(f) or {}
    prm = data.setdefault('mission_action_client', {}).setdefault('ros__parameters', {})
    deg = round(math.degrees(yaw), 1)
    if args.name == 'home':
        prm['home_pose'] = [round(x, 3), round(y, 3), deg]
    else:
        n = int(args.name)
        prm[f'table_{n}'] = [round(x + ahead * math.cos(yaw), 3), round(y + ahead * math.sin(yaw), 3), deg]
        if n not in prm.setdefault('sequence', []):
            prm['sequence'] = sorted(prm['sequence'] + [n])
    prm.setdefault('home_pose', [0.0, 0.0, 0.0])
    if not prm.get('sequence'):
        prm.pop('sequence', None)
    with open(path + '.tmp', 'w', encoding='utf-8') as f:
        f.write('# record_table 이 만든 실제 차 미션 위치 (지도 좌표, yaw 는 deg)\n')
        yaml.safe_dump(data, f, default_flow_style=None, sort_keys=False)
    os.replace(path + '.tmp', path)
    print(f'저장: {args.name} = 차 위치 ({x:.2f}, {y:.2f}, {deg:.0f}°) -> {path}')
    print(f'방문 순서: Home -> {" -> ".join(f"T{t}" for t in prm.get("sequence", [])) or "(아직 없음)"} -> Home')

    if args.name != 'home' and not args.dock:
        d = front_distance(scans[-1]) if scans else None
        if d is None or not 0.25 < d < 0.7:
            seen = '보이지 않습니다' if d is None else f'{d:.2f} m 앞에 있습니다'
            print(f'주의: 정면의 면이 라이다에서 {seen}. 정밀 주차를 쓰려면 0.3 ~ 0.5 m 앞에 세우고 다시 저장하세요. '
                  '들르기만 할 거면 parking:=false 로 실행하면 됩니다.')


if __name__ == '__main__':
    main()
