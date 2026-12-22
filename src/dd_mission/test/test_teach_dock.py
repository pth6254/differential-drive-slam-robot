"""가르친 자리 정위치 모의 주행: 다리만 있는 책상 앞."""
import math

import numpy as np

from dd_mission.teach_dock import TeachDock
from test_object_dock import box, cast, clip


def desk_room(clutter=()):
    """로봇이 (0, 0) 에 가르친 자리. 앞에 다리 4개짜리 책상, 뒤쪽 벽과 옆 서랍장."""
    legs = [box(x, y, 0.04, 0.04) for x in (0.20, 0.75) for y in (-0.55, 0.55)]
    walls = [((1.1, -2.5), (1.1, 2.0)), ((-2.6, 2.0), (1.1, 2.0)), ((-2.6, -2.5), (-2.6, 2.0))]
    return sum(legs, []) + box(0.3, -1.3, 0.4, 0.5) + walls + list(clutter)


def simulate(seed, start, clutter=(), noise=0.005):
    rng = np.random.default_rng(seed)
    room, taught = desk_room(clutter), desk_room()
    dock = TeachDock()
    dock.load(np.concatenate([cast((0.0, 0.0, 0.0), taught, rng, noise) for _ in range(8)]))
    pose, odo = list(start), [0.0, 0.0, 0.0]
    kv, kw = 1 + rng.uniform(-0.03, 0.03), 1 + rng.uniform(-0.05, 0.05)
    v = w = 0.0
    cmd, queue, next_scan, dt = [(0.0, 0.0)] * 3, [], 0.0, 0.05
    for i in range(int(150 / dt)):
        t = i * dt
        u = cmd[-3]
        v += clip(u[0] - v, 0.25 * dt)
        w += clip(u[1] - w, 3.0 * dt)
        for p, a, b in ((pose, 1, 1), (odo, kv, kw)):
            p[2] += w * b * dt
            p[0] += v * a * math.cos(p[2]) * dt
            p[1] += v * a * math.sin(p[2]) * dt
        dock.add_odom(t, *odo)
        if t >= next_scan:
            queue.append((t, cast(pose, room, rng, noise)))
            next_scan += 1 / 7
        while queue and queue[0][0] + 0.1 <= t:
            dock.add_scan(*queue.pop(0))
        a, b, done = dock.step(t, v, w)
        cmd.append((a, b))
        if done is not None:
            return done, (pose[0], pose[1], math.degrees(pose[2])), t, dock
    return None, tuple(pose), 150, dock


def starts(n, seed):
    r = np.random.default_rng(seed)
    return [(-r.uniform(0.1, 0.45), r.uniform(-0.15, 0.15), math.radians(r.uniform(-15, 15))) for _ in range(n)]


def test_returns_to_taught_pose():
    for seed, start in enumerate(starts(5, 1)):
        ok, e, _, dock = simulate(seed, start)
        assert ok, (seed, start, dock.state, dock.message)
        assert abs(e[0]) < 0.015 and abs(e[1]) < 0.02 and abs(e[2]) < 2.5, (seed, e)


def test_moved_chair_is_ignored():
    ok, e, _, dock = simulate(3, (-0.3, 0.08, 0.1), clutter=box(-0.6, 1.0, 0.3, 0.3))
    assert ok, dock.message
    assert abs(e[0]) < 0.015 and abs(e[1]) < 0.02


def test_wrong_place_is_refused():
    dock = TeachDock()
    rng = np.random.default_rng(0)
    dock.load(cast((0.0, 0.0, 0.0), desk_room(), rng, 0.005))
    other = box(0.6, 0.3, 0.5, 0.3) + [((1.6, -3), (1.9, 3)), ((-3, -1.0), (1.6, -1.2)), ((-1.2, -1), (-1.4, 3))]
    assert dock.detect(cast((0.0, 0.0, 0.0), other, rng, 0.005)) is None
