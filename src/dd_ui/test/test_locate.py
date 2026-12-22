"""내 위치 찾기: 지도 전체에서 찾기, 비슷한 곳 구별, 지도에 없는 곳, 들어 옮김 감지."""
import math

import numpy as np
import pytest

from dd_ui.locate import Locator, is_sure, turn
from dd_ui.web_ui import MoveWatch


def room(symmetric=False):
    """8 x 6 m 방. symmetric 이 아니면 한쪽 구석에 칸막이가 있다."""
    a = np.zeros((120, 160), int)
    a[[0, -1]] = a[:, [0, -1]] = 100
    if not symmetric:
        a[60:120, 100] = 100
        a[30, 0:40] = 100
    return Locator(a, 0.05, -4.0, -3.0)


def look(m, pose):
    """pose 에서 본 라이다 점 (차 기준)."""
    ang, t = np.arange(0, 2 * np.pi, np.pi / 180), np.arange(0.1, 10, 0.025)
    r, c, ok = m.cells(pose[0] + t * np.cos(pose[2] + ang)[:, None], pose[1] + t * np.sin(pose[2] + ang)[:, None])
    d = t[(m.wall[r, c] & ok).argmax(1)]
    return np.stack([d * np.cos(ang), d * np.sin(ang)], 1)


@pytest.mark.parametrize('pose', [(2.5, 1.5, 2.0), (-3.0, -2.3, -1.2)])
def test_finds_pose_anywhere(pose):
    m = room()
    f = m.search(look(m, pose))
    assert is_sure(f)
    assert math.hypot(f[0][0] - pose[0], f[0][1] - pose[1]) < 0.08 and abs(turn(f[0][2] - pose[2])) < math.radians(2)


def test_lookalike_places_are_all_shown_and_not_sure():
    m = room(symmetric=True)
    f = m.search(look(m, (2.0, 1.0, 0.5)))
    assert len(f) >= 2 and not is_sure(f)              # 반대쪽 (-2, -1) 과 구별할 수 없다


def test_too_few_points_is_refused():
    with pytest.raises(ValueError):
        room().search([[1.0, 0.0]] * 200)


def test_startup_check():
    m, true = room(), (2.5, 1.5, 2.0)
    p = look(m, true)
    assert m.check((2.4, 1.55, 2.05), p)[0] == 'ok'           # 조금 어긋난 것은 스스로 맞춰진다
    v, _, best = m.check((0.0, 0.0, -1.1), p)                 # 다른 곳, 거의 반대 방향
    assert v == 'bad' and math.hypot(best[0] - 2.5, best[1] - 1.5) < 0.1
    assert m.check(true, [[1.0, 0.0]] * 200)[0] == 'unsure'


CALM, SHAKE = (0.01, 0, 0, 0.1, 0, 9.8), (0.6, 0.2, 0, 0.1, 0, 9.8)


def watch(steps, w=None, t=0.0):
    w, out = w or MoveWatch(), []
    for i, (odom, imu) in enumerate(steps):
        out.append(w.feed(t + i * 0.1, odom, imu))
    return out


def test_lift_is_noticed_only_while_wheels_are_still():
    here = (0.0, 0.0, 0.0)
    assert not any(watch([(here, CALM)] * 40))
    assert any(watch([(here, CALM)] * 40 + [(here, SHAKE)] * 6))
    assert not any(watch([(here, CALM)] * 40 + [(here, SHAKE)] * 2 + [(here, CALM)] * 20))      # 툭 건드림
    assert not any(watch([(here, CALM)] * 20 + [((i * 0.01, 0, 0), SHAKE) for i in range(40)]))  # 스스로 주행
