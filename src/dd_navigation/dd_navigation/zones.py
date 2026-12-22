"""진입 금지 구역 / 감속 구역 도구.

구역은 지도 폴더의 zones.yaml 에 다각형 좌표(map 기준, m)로 적는다.
이 도구가 그 좌표로 Nav2 costmap 필터용 마스크 그림을 만든다.

    <지도 폴더>/zones.yaml      : 원본 (사람이 고치는 파일)
    <지도 폴더>/keepout.pgm/yaml : 진입 금지 마스크 (자동 생성, 0=통과, 100=금지)
    <지도 폴더>/speed.pgm/yaml   : 감속 마스크 (자동 생성, 0=제한 없음, 1~100=최고 속도의 %)

사용법 (Pi 에서):
    ros2 run dd_navigation zones room2 draw    # RViz 'Publish Point' 로 꼭짓점을 찍어 구역 추가
    ros2 run dd_navigation zones room2 list    # 구역 목록
    ros2 run dd_navigation zones room2 delete <번호>
    ros2 run dd_navigation zones room2 build   # zones.yaml 을 손으로 고친 뒤 마스크 다시 만들기

robot.launch.py 는 map:=<이름> 으로 켤 때 zones.yaml 이 있으면 마스크를 다시 만들고 필터를 켠다.
draw / delete 는 자율주행이 켜져 있으면 바로 반영한다 (마스크 서버에 다시 읽기 요청).
"""
import argparse
import math
import os
import sys
import threading

import numpy as np
import yaml
from PIL import Image, ImageDraw

DEFAULT_MAPS = os.path.expanduser('~/DD_SLAM/maps')
DEFAULT_MARGIN = 0.15   # 금지 구역을 이만큼 넓힌다 (m). 차 중심만 막히므로 차체 반경(0.14)만큼 여유
HEADER = """\
# 진입 금지 / 감속 구역 (좌표: map 기준, m)
# - RViz 'Publish Point' 로 찍은 좌표를 쓰면 된다. 꼭짓점은 3개 이상, 순서대로 (시계/반시계 상관없음)
# - keepout_margin: 금지 구역을 이만큼 넓혀서 막는다. 차는 '중심'만 검사하므로 차체(반경 0.14 m)가 들어가지 않게 여유를 둔다
# - speed.percent: 그 구역 안 최고 속도 (평소 속도의 %). 겹치면 작은 값
# 고친 뒤: ros2 run dd_navigation zones <지도> build  (또는 자율주행을 다시 켜면 자동으로 다시 만듦)
"""


# ------------------------------------------------------------------ 파일
def map_dir(name, maps=DEFAULT_MAPS):
    d = name if os.path.isdir(name) and os.path.sep in name else os.path.join(maps, name)
    if not os.path.isfile(os.path.join(d, 'map.yaml')):
        raise SystemExit(f'지도가 없습니다: {d}/map.yaml')
    return d


def load_zones(d):
    f = os.path.join(d, 'zones.yaml')
    z = {}
    if os.path.isfile(f):
        with open(f, encoding='utf-8') as fp:
            z = yaml.safe_load(fp) or {}
    z.setdefault('keepout_margin', DEFAULT_MARGIN)
    z['keepout'] = z.get('keepout') or []
    z['speed'] = z.get('speed') or []
    return z


def save_zones(d, z):
    body = {'keepout_margin': z['keepout_margin'], 'keepout': z['keepout'], 'speed': z['speed']}
    tmp = os.path.join(d, 'zones.yaml.tmp')
    with open(tmp, 'w', encoding='utf-8') as fp:
        fp.write(HEADER)
        yaml.safe_dump(body, fp, allow_unicode=True, sort_keys=False, default_flow_style=None)
    os.replace(tmp, os.path.join(d, 'zones.yaml'))


def check_zones(z):
    """잘못 적힌 구역을 찾아 사람이 읽을 오류 문장 목록으로 돌려준다."""
    errs = []
    if not isinstance(z['keepout_margin'], (int, float)) or not 0 <= z['keepout_margin'] <= 1.0:
        errs.append('keepout_margin 은 0 ~ 1.0 (m) 이어야 합니다')
    for kind in ('keepout', 'speed'):
        for i, zone in enumerate(z[kind], 1):
            tag = f'{kind} {i}번 ({zone.get("name", "")})'
            pts = zone.get('points')
            if not isinstance(pts, list) or len(pts) < 3 or not all(
                    isinstance(p, (list, tuple)) and len(p) == 2 and
                    all(isinstance(v, (int, float)) for v in p) for p in pts):
                errs.append(f'{tag}: points 는 [x, y] 꼭짓점 3개 이상')
            if kind == 'speed':
                pc = zone.get('percent')
                if not isinstance(pc, (int, float)) or not 1 <= pc <= 100:
                    errs.append(f'{tag}: percent 는 1 ~ 100')
    return errs


def self_intersects(points):
    """다각형 변끼리 엇갈리는지 (꼭짓점을 둘레 순서가 아니게 찍으면 모래시계 모양이 된다)."""
    def side(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    n = len(points)
    edges = [(points[i], points[(i + 1) % n]) for i in range(n)]
    for i in range(n):
        for j in range(i + 2, n):
            if i == 0 and j == n - 1:
                continue   # 이웃한 변
            (a, b), (c, d) = edges[i], edges[j]
            if side(a, b, c) * side(a, b, d) < 0 and side(c, d, a) * side(c, d, b) < 0:
                return True
    return False


def order_points(points):
    """가운데를 기준으로 각도 순서로 다시 줄 세운다 (볼록한 모양이면 찍은 순서와 상관없이 둘레 순서가 된다)."""
    cx = sum(p[0] for p in points) / len(points)
    cy = sum(p[1] for p in points) / len(points)
    return sorted(points, key=lambda p: math.atan2(p[1] - cy, p[0] - cx))


def read_map_info(d):
    with open(os.path.join(d, 'map.yaml'), encoding='utf-8') as fp:
        m = yaml.safe_load(fp)
    img = m['image'] if os.path.isabs(m['image']) else os.path.join(d, m['image'])
    w, h = Image.open(img).size
    return {'res': float(m['resolution']), 'ox': float(m['origin'][0]), 'oy': float(m['origin'][1]),
            'w': w, 'h': h}


# ------------------------------------------------------------------ 마스크
def to_pixels(points, info):
    """map 좌표(m) -> 그림 좌표 (열, 행). 그림의 맨 위 행이 y 가 가장 큰 쪽."""
    r = info['res']
    return [((x - info['ox']) / r, info['h'] - (y - info['oy']) / r) for x, y in points]


def fill(points, info):
    im = Image.new('L', (info['w'], info['h']), 0)
    ImageDraw.Draw(im).polygon(to_pixels(points, info), fill=1, outline=1)
    return np.array(im, dtype=bool)


def dilate(mask, radius_px):
    """원판 모양으로 넓힌다 (scipy 없이)."""
    if radius_px <= 0:
        return mask
    out = mask.copy()
    h, w = mask.shape
    for dy in range(-radius_px, radius_px + 1):
        for dx in range(-radius_px, radius_px + 1):
            if dx * dx + dy * dy > radius_px * radius_px:
                continue
            src = mask[max(0, -dy):h - max(0, dy), max(0, -dx):w - max(0, dx)]
            out[max(0, dy):h - max(0, -dy), max(0, dx):w - max(0, -dx)] |= src
    return out


def make_masks(z, info):
    """(keepout, speed) uint8 배열. keepout: 0/100, speed: 0 또는 1~100 (%)."""
    keep = np.zeros((info['h'], info['w']), bool)
    for zone in z['keepout']:
        keep |= fill(zone['points'], info)
    keep = dilate(keep, int(math.ceil(z['keepout_margin'] / info['res'] - 1e-9)))
    speed = np.zeros((info['h'], info['w']), np.uint8)
    for zone in z['speed']:
        m = fill(zone['points'], info)
        pc = int(round(zone['percent']))
        speed[m] = np.where(speed[m] == 0, pc, np.minimum(speed[m], pc))
    return keep.astype(np.uint8) * 100, speed


def write_mask(d, stem, arr, info):
    """map_server 'raw' 모드: 그림의 밝기 값이 그대로 칸 값이 된다 (0~100)."""
    Image.fromarray(arr, 'L').save(os.path.join(d, stem + '.pgm'))
    meta = {'image': stem + '.pgm', 'mode': 'raw', 'resolution': info['res'],
            'origin': [info['ox'], info['oy'], 0.0], 'negate': 0,
            'occupied_thresh': 0.65, 'free_thresh': 0.196}
    with open(os.path.join(d, stem + '.yaml'), 'w', encoding='utf-8') as fp:
        fp.write('# zones.yaml 에서 자동 생성. 직접 고치지 말 것\n')
        yaml.safe_dump(meta, fp, sort_keys=False, default_flow_style=None)


def build(d, quiet=False):
    """zones.yaml -> 마스크 2개. 구역이 없는 종류는 빈 마스크 (나중에 draw 로 추가해도 바로 반영되게).
    돌려주는 값: {'keepout': yaml 경로, 'speed': yaml 경로}"""
    z = load_zones(d)
    errs = check_zones(z)
    if errs:
        raise SystemExit('zones.yaml 오류:\n  ' + '\n  '.join(errs))
    for kind in ('keepout', 'speed'):
        for i, zone in enumerate(z[kind], 1):
            if self_intersects(zone['points']) and not quiet:
                print(f'주의: {kind} {i}번 ({zone.get("name", "")}) 은 변이 엇갈립니다 (꼭짓점 순서). '
                      '모래시계 모양으로 일부가 빠질 수 있습니다')
    info = read_map_info(d)
    keep, speed = make_masks(z, info)
    out = {}
    for stem, arr in (('keepout', keep), ('speed', speed)):
        write_mask(d, stem, arr, info)
        out[stem] = os.path.join(d, stem + '.yaml')
    if not quiet:
        cell = info['res'] ** 2
        print(f'마스크 생성: 금지 {len(z["keepout"])}개 ({(keep > 0).sum() * cell:.2f} m², 여유 {z["keepout_margin"]} m 포함), '
              f'감속 {len(z["speed"])}개 ({(speed > 0).sum() * cell:.2f} m²)')
    return out


def list_zones(d):
    z = load_zones(d)
    if not z['keepout'] and not z['speed']:
        print('구역 없음')
    n = 0
    for kind, label in (('keepout', '금지'), ('speed', '감속')):
        for zone in z[kind]:
            n += 1
            xs, ys = zip(*zone['points'])
            extra = f' {zone["percent"]}%' if kind == 'speed' else ''
            print(f'{n:2d}. [{label}{extra}] {zone.get("name", "")}  꼭짓점 {len(xs)}개, '
                  f'x {min(xs):.2f}~{max(xs):.2f}, y {min(ys):.2f}~{max(ys):.2f}')
    return z


def delete_zone(d, number):
    z = load_zones(d)
    flat = [('keepout', i) for i in range(len(z['keepout']))] + [('speed', i) for i in range(len(z['speed']))]
    if not 1 <= number <= len(flat):
        raise SystemExit(f'{number}번 구역이 없습니다 (1 ~ {len(flat)})')
    kind, i = flat[number - 1]
    gone = z[kind].pop(i)
    save_zones(d, z)
    print(f'삭제: [{kind}] {gone.get("name", "")}')


# ------------------------------------------------------------------ 실행 중인 자율주행에 반영
def reload_servers(node, paths, spinning=False):
    """켜져 있는 마스크 서버에 새 마스크를 다시 읽게 한다. 꺼져 있으면 다음 실행 때 반영.
    spinning: 다른 스레드가 이미 node 를 spin 중이면 True (그때는 응답을 기다리기만 한다)."""
    import time
    from nav2_msgs.srv import LoadMap
    import rclpy
    for stem in ('keepout', 'speed'):
        cli = node.create_client(LoadMap, f'/{stem}_mask_server/load_map')
        if not cli.wait_for_service(timeout_sec=1.0):
            print(f'  {stem}: 마스크 서버가 꺼져 있음 -> 다음 자율주행 실행 때 반영')
            continue
        fut = cli.call_async(LoadMap.Request(map_url=paths[stem]))
        if spinning:
            end = time.time() + 5.0
            while not fut.done() and time.time() < end:
                time.sleep(0.05)
        else:
            rclpy.spin_until_future_complete(node, fut, timeout_sec=5.0)
        ok = fut.result() is not None and fut.result().result == LoadMap.Response.RESULT_SUCCESS
        print(f'  {stem}: ' + ('자율주행에 바로 반영됨' if ok else '반영 실패 -> 자율주행을 다시 켜세요'))


def draw(d):
    import rclpy
    from geometry_msgs.msg import PointStamped
    rclpy.init()
    node = rclpy.create_node('zones_draw')
    pts, lock = [], threading.Lock()

    def on_point(msg):
        if msg.header.frame_id not in ('map', '/map'):
            print(f'\n  ! {msg.header.frame_id} 기준 점은 무시합니다. RViz Fixed Frame 을 map 으로 하세요')
            return
        with lock:
            pts.append([round(msg.point.x, 3), round(msg.point.y, 3)])
            print(f'\n  점 {len(pts)}: ({msg.point.x:.2f}, {msg.point.y:.2f})', flush=True)

    node.create_subscription(PointStamped, '/clicked_point', on_point, 10)
    spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin.start()
    print(__doc__.split('사용법')[0].strip().splitlines()[0])
    print('RViz 위쪽 도구 막대의 [Publish Point] 를 누르고 지도에서 구역의 꼭짓점을 차례로 찍으세요.')
    print('(한 점 찍을 때마다 Publish Point 를 다시 눌러야 합니다.)')
    try:
        while True:
            with lock:
                pts.clear()
            input('\n꼭짓점을 다 찍었으면 Enter (끝내려면 Ctrl-C) ')
            with lock:
                poly = list(pts)
            if len(poly) < 3:
                print(f'  점이 {len(poly)}개입니다. 3개 이상 찍어야 합니다.')
                continue
            if self_intersects(poly):
                poly = order_points(poly)
                print('  꼭짓점 순서가 엇갈려 둘레 순서로 다시 정렬했습니다')
            kind = input('  종류: k = 진입 금지, s = 감속, 그 외 = 취소 > ').strip().lower()
            if kind not in ('k', 's'):
                print('  취소')
                continue
            zone = {'name': input('  이름 (예: 계단 앞) > ').strip() or f'구역 {len(poly)}점', 'points': poly}
            if kind == 's':
                while True:
                    try:
                        pc = int(input('  최고 속도 (평소의 %, 1~100) > '))
                        if 1 <= pc <= 100:
                            break
                    except ValueError:
                        pass
                    print('  1 ~ 100 사이 숫자')
                zone['percent'] = pc
            z = load_zones(d)
            z['keepout' if kind == 'k' else 'speed'].append(zone)
            save_zones(d, z)
            reload_servers(node, build(d), spinning=True)
    except (KeyboardInterrupt, EOFError):
        print('\n끝')
    finally:
        rclpy.try_shutdown()      # spin 스레드를 먼저 멈춘 뒤 node 를 지운다 (반대 순서면 비정상 종료)
        spin.join(timeout=2.0)
        node.destroy_node()


def main(argv=None):
    ap = argparse.ArgumentParser(description='진입 금지 / 감속 구역 도구')
    ap.add_argument('map', help='지도 이름 (예: room2) 또는 지도 폴더 경로')
    ap.add_argument('command', choices=['draw', 'list', 'build', 'delete'])
    ap.add_argument('number', nargs='?', type=int, help='delete 할 구역 번호 (list 로 확인)')
    ap.add_argument('--maps', default=DEFAULT_MAPS, help='지도 폴더 (기본 ~/DD_SLAM/maps)')
    a = ap.parse_args(argv)
    d = map_dir(a.map, a.maps)
    if a.command == 'list':
        list_zones(d)
    elif a.command == 'build':
        build(d)
    elif a.command == 'delete':
        if a.number is None:
            raise SystemExit('삭제할 번호를 주세요: zones <지도> delete <번호>')
        delete_zone(d, a.number)
        paths = build(d)
        import rclpy
        rclpy.init()
        node = rclpy.create_node('zones_delete')
        reload_servers(node, paths)
        node.destroy_node()
        rclpy.try_shutdown()
    else:
        draw(d)


if __name__ == '__main__':
    sys.exit(main())
