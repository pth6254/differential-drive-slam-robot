"""zones 도구 시험: 좌표 -> 마스크 변환, 여유 넓히기, 감속 겹침, 입력 검사, 파일 저장."""
import os

import numpy as np
import yaml
from PIL import Image

from dd_navigation import zones

INFO = {'res': 0.05, 'ox': -2.0, 'oy': -1.0, 'w': 80, 'h': 60}   # 4 m x 3 m


def cell(arr, x, y, info=INFO):
    """map 좌표 (x, y) 칸의 값."""
    r = info['res']
    return arr[int(info['h'] - (y - info['oy']) / r), int((x - info['ox']) / r)]


def zone_set(keepout=(), speed=(), margin=0.0):
    return {'keepout_margin': margin, 'keepout': list(keepout), 'speed': list(speed)}


SQUARE = [[0.0, 0.0], [0.5, 0.0], [0.5, 0.5], [0.0, 0.5]]


def test_keepout_square_lands_on_right_cells():
    keep, speed = zones.make_masks(zone_set(keepout=[{'points': SQUARE}]), INFO)
    assert cell(keep, 0.25, 0.25) == 100
    assert cell(keep, 0.25, 0.7) == 0       # 위로 벗어남 (y 축 방향이 뒤집히지 않았는지)
    assert cell(keep, -0.2, 0.25) == 0
    assert speed.max() == 0
    area = (keep > 0).sum() * INFO['res'] ** 2
    assert 0.24 <= area <= 0.31            # 0.25 m² (+ 경계 칸)


def test_margin_grows_keepout():
    keep0, _ = zones.make_masks(zone_set(keepout=[{'points': SQUARE}], margin=0.0), INFO)
    keep1, _ = zones.make_masks(zone_set(keepout=[{'points': SQUARE}], margin=0.15), INFO)
    assert cell(keep0, 0.62, 0.25) == 0 and cell(keep1, 0.62, 0.25) == 100   # 오른쪽 0.12 m 밖
    assert cell(keep1, 0.72, 0.25) == 0                                       # 0.22 m 밖은 그대로
    assert (keep1 > 0).sum() > (keep0 > 0).sum()


def test_speed_overlap_takes_smaller_percent():
    big = {'points': [[-1, -0.5], [1, -0.5], [1, 0.5], [-1, 0.5]], 'percent': 60}
    small = {'points': SQUARE, 'percent': 30}
    _, speed = zones.make_masks(zone_set(speed=[small, big]), INFO)
    assert cell(speed, -0.5, 0.0) == 60
    assert cell(speed, 0.25, 0.25) == 30
    assert cell(speed, 1.5, 0.0) == 0
    _, speed2 = zones.make_masks(zone_set(speed=[big, small]), INFO)   # 순서가 달라도 같다
    assert np.array_equal(speed, speed2)


def test_check_rejects_bad_zones():
    bad = zone_set(keepout=[{'points': [[0, 0], [1, 1]]}],
                   speed=[{'points': SQUARE, 'percent': 0}, {'points': SQUARE}], margin=3)
    errs = zones.check_zones(bad)
    assert len(errs) == 4
    assert zones.check_zones(zone_set(keepout=[{'points': SQUARE}],
                                      speed=[{'points': SQUARE, 'percent': 50}])) == []


def test_build_writes_raw_masks_matching_map(tmp_path):
    d = str(tmp_path)
    Image.fromarray(np.full((INFO['h'], INFO['w']), 254, np.uint8), 'L').save(os.path.join(d, 'map.pgm'))
    with open(os.path.join(d, 'map.yaml'), 'w') as fp:
        yaml.safe_dump({'image': 'map.pgm', 'mode': 'trinary', 'resolution': 0.05,
                        'origin': [-2.0, -1.0, 0], 'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.196}, fp)
    z = zones.load_zones(d)
    z['keepout'].append({'name': '계단', 'points': SQUARE})
    z['speed'].append({'name': '문', 'points': [[-1.5, -0.5], [-1, -0.5], [-1, 0]], 'percent': 40})
    zones.save_zones(d, z)
    out = zones.build(d, quiet=True)
    for stem in ('keepout', 'speed'):
        meta = yaml.safe_load(open(out[stem]))
        assert meta['mode'] == 'raw' and meta['origin'][:2] == [-2.0, -1.0] and meta['resolution'] == 0.05
        assert Image.open(os.path.join(d, stem + '.pgm')).size == (INFO['w'], INFO['h'])
    keep = np.array(Image.open(os.path.join(d, 'keepout.pgm')))
    assert set(np.unique(keep)) == {0, 100}
    assert zones.load_zones(d)['keepout'][0]['name'] == '계단'      # 한글 이름 보존
    zones.delete_zone(d, 1)
    zones.build(d, quiet=True)
    assert np.array(Image.open(os.path.join(d, 'keepout.pgm'))).max() == 0   # 지우면 빈 마스크


def test_crossed_corners_are_detected_and_reordered():
    bow = [[0, 0], [1, 1], [1, 0], [0, 1]]                       # 모래시계
    assert zones.self_intersects(bow)
    fixed = zones.order_points(bow)
    assert not zones.self_intersects(fixed) and sorted(fixed) == sorted(bow)
    assert not zones.self_intersects(SQUARE)
