"""저장된 지도 관리: 장소, 이름 변경, 휴지통, 잘못 찍힌 점 지우기 (ROS 없음, 파일만 다룬다).

장소는 <지도>/places.yaml, 지운 지도는 <지도 폴더>/.trash/<이름>__<시각>/ 에 둔다.
"""
import math
import os
import re
import shutil
import time

import cv2
import numpy as np
import yaml
from dd_navigation import zones
from PIL import Image

from dd_ui.robot_process import NAME_RE, SAVING, UiError, list_maps, map_folder, maps_dir

PLACES = 'places.yaml'
ORIGINAL = 'map_original.pgm'           # 점을 지우기 전 처음 지도
TRASH_RE = re.compile(r'^([A-Za-z0-9][A-Za-z0-9_-]{0,39})__(\d{8}-\d{6})$')


def replace_file(path, write):
    """다 쓴 뒤에 바꿔치기한다. 쓰다가 꺼져도 이전 파일이 남는다."""
    tmp = path + '.tmp'
    try:
        with open(tmp, 'wb') as f:
            write(f)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, path)
    finally:
        if os.path.exists(tmp):
            os.remove(tmp)


# ---------------------------------------------------------------- 장소
def load_places(d):
    path = os.path.join(d, PLACES)
    if not os.path.isfile(path):
        return []
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    return [{'name': str(p['name']), **{k: float(p[k]) for k in ('x', 'y', 'yaw')}} for p in data.get('places') or []]


def save_places(d, places):
    text = '# 웹 화면에서 저장한 장소. 좌표는 이 지도 기준 (m, rad)\n' + yaml.safe_dump(
        {'places': places}, allow_unicode=True, sort_keys=False)
    replace_file(os.path.join(d, PLACES), lambda f: f.write(text.encode()))


def add_place(d, name, x, y, yaw, overwrite=False):
    name = ' '.join(str(name or '').split())[:20]
    if not name:
        raise UiError('장소 이름을 적으세요')
    places = load_places(d)
    new = {'name': name, 'x': round(x, 3), 'y': round(y, 3), 'yaw': round(math.atan2(math.sin(yaw), math.cos(yaw)), 4)}
    same = [i for i, p in enumerate(places) if p['name'] == name]
    if same and not overwrite:
        raise UiError(f'같은 이름의 장소가 있습니다: {name}')
    if same:
        places[same[0]] = new
    elif len(places) >= 50:
        raise UiError('장소는 지도마다 50개까지 저장할 수 있습니다')
    else:
        places.append(new)
    save_places(d, places)


def delete_place(d, name):
    places = load_places(d)
    left = [p for p in places if p['name'] != name]
    if len(left) == len(places):
        raise UiError('장소 목록이 바뀌었습니다. 다시 시도하세요')
    save_places(d, left)


# ---------------------------------------------------------------- 목록, 이름, 휴지통
def details():
    out = []
    for m in list_maps():
        d = map_folder(m['name'])
        try:
            i, z = zones.read_map_info(d), zones.load_zones(d)
            m.update(size=[round(i['w'] * i['res'], 1), round(i['h'] * i['res'], 1)],
                     zones=len(z['keepout']) + len(z['speed']), places=len(load_places(d)))
        except Exception:  # noqa: BLE001  하나가 깨져도 나머지는 보여 준다
            m['broken'] = True
        m['date'] = time.strftime('%m-%d %H:%M', time.localtime(os.path.getmtime(os.path.join(d, 'map.yaml'))))
        m['edited'] = os.path.isfile(os.path.join(d, ORIGINAL))
        out.append(m)
    return {'maps': out, 'trash': list_trash()}


def trash_dir():
    return os.path.join(maps_dir(), '.trash')


def list_trash():
    if not os.path.isdir(trash_dir()):
        return []
    got = [(m.group(2), m.group(1), n) for n in os.listdir(trash_dir()) if (m := TRASH_RE.match(n))]
    return [{'id': n, 'name': name, 'date': f'{t[4:6]}-{t[6:8]} {t[9:11]}:{t[11:13]}'} for t, name, n in sorted(got, reverse=True)]


def trash_folder(item):
    d = os.path.join(trash_dir(), item) if isinstance(item, str) and TRASH_RE.match(item) else ''
    if not d or os.path.islink(d) or not os.path.isdir(d):
        raise UiError('휴지통에 없는 지도입니다')
    return d


def free_name(name):
    d = map_folder(name, must_exist=False)
    if name == SAVING:
        raise UiError('쓸 수 없는 이름입니다')
    if os.path.exists(d):
        raise UiError(f'같은 이름의 지도가 있습니다: {name}')
    if any(m['name'].lower() == name.lower() for m in list_maps()):
        raise UiError(f'대소문자만 다른 지도가 있어 헷갈립니다. 다른 이름을 쓰세요: {name}')
    return d


def rename(name, new):
    d = map_folder(name)
    if isinstance(new, str) and NAME_RE.match(new) and new != name and new.lower() == name.lower() and not os.path.exists(
            os.path.join(maps_dir(), new)):
        os.rename(d, os.path.join(maps_dir(), new))         # 같은 지도의 대소문자만 바꾸는 것은 된다
        return
    os.rename(d, free_name(new))


def to_trash(name):
    d = map_folder(name)
    os.makedirs(trash_dir(), exist_ok=True)
    target = os.path.join(trash_dir(), f'{name}__{time.strftime("%Y%m%d-%H%M%S")}')
    if os.path.exists(target):
        raise UiError('잠시 뒤 다시 시도하세요')
    os.rename(d, target)


def restore(item):
    d = trash_folder(item)
    os.rename(d, free_name(TRASH_RE.match(item).group(1)))


def purge(item):
    shutil.rmtree(trash_folder(item))


# ---------------------------------------------------------------- 잘못 찍힌 점 지우기
def erase(d, points):
    """다각형 안의 벽을 빈 곳으로 바꾼다. 모르는 곳은 그대로 둔다. 지운 칸 수를 돌려준다."""
    path, i = os.path.join(d, 'map.pgm'), zones.read_map_info(d)
    g = np.array(Image.open(path).convert('L'))
    p = np.array([[(x - i['ox']) / i['res'], g.shape[0] - (y - i['oy']) / i['res']] for x, y in points])
    mask = np.zeros_like(g)
    cv2.fillPoly(mask, [np.floor(p).astype(np.int32)], 1)
    hit = (mask > 0) & (g < 50)
    n = int(hit.sum())
    if not n:
        raise UiError('고른 곳 안에 지울 검은 점이 없습니다')
    keep = os.path.join(d, ORIGINAL)
    if not os.path.isfile(keep):
        shutil.copy2(path, keep)
    g[hit] = 254
    replace_file(path, lambda f: Image.fromarray(g).save(f, 'PPM'))
    return n


def undo_erase(d):
    keep = os.path.join(d, ORIGINAL)
    if not os.path.isfile(keep):
        raise UiError('되돌릴 것이 없습니다')
    os.replace(keep, os.path.join(d, 'map.pgm'))
