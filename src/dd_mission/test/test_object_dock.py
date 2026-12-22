"""물체 앞 정차 모의 주행: 잡음, 스캔 지연, 모터 지연, 바퀴 오차를 넣고 실제 오차를 잰다."""
import math

import numpy as np
import pytest

from dd_mission.object_dock import ObjectDock

LIDAR_X = 0.037


def cast(pose, walls, rng, noise):
    """라이다 한 바퀴 -> base 좌표 점들."""
    x, y, yaw = pose
    lx, ly = x + LIDAR_X * math.cos(yaw), y + LIDAR_X * math.sin(yaw)
    a = np.radians(np.arange(-180, 180, 0.5))
    dx, dy = np.cos(a + yaw), np.sin(a + yaw)
    r = np.full(len(a), np.inf)
    for (ax, ay), (bx, by) in walls:
        ex, ey = bx - ax, by - ay
        den = dx * ey - dy * ex
        den = np.where(np.abs(den) < 1e-9, 1e-9, den)
        k = ((ax - lx) * ey - (ay - ly) * ex) / den
        s = ((ax - lx) * dy - (ay - ly) * dx) / den
        r = np.where((k > 0) & (s >= 0) & (s <= 1) & (k < r), k, r)
    r = r + rng.normal(0, noise, len(r))
    ok = np.isfinite(r) & (r > 0.12) & (r < 12) & (rng.random(len(r)) > 0.05)
    return np.stack([LIDAR_X + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1)


def box(cx, cy, w, d):
    """앞면 가운데가 (cx, cy), 폭 w, 깊이 d 인 상자 (로봇은 -x 쪽)."""
    p = [(cx, cy - w / 2), (cx, cy + w / 2), (cx + d, cy + w / 2), (cx + d, cy - w / 2)]
    return [(p[i], p[(i + 1) % 4]) for i in range(4)]


def simulate(seed, width, start, extra=(), noise=0.005):
    rng = np.random.default_rng(seed)
    walls = box(0.0, 0.0, width, 0.15) + [((1.0, -3), (1.0, 3))] + list(extra)
    pose, odo = list(start), [0.0, 0.0, 0.0]
    kv, kw = 1 + rng.uniform(-0.03, 0.03), 1 + rng.uniform(-0.05, 0.05)       # 바퀴 계산 오차
    dock = ObjectDock()
    v = w = 0.0
    cmd, queue, next_scan, dt = [(0.0, 0.0)] * 3, [], 0.0, 0.05
    closest = 9.0
    for i in range(int(180 / dt)):
        t = i * dt
        u = cmd[-3]                                                           # 명령 지연 0.1 s
        v += clip(u[0] - v, 0.25 * dt)
        w += clip(u[1] - w, 3.0 * dt)
        for p, a, b in ((pose, 1, 1), (odo, kv, kw)):
            p[2] += w * b * dt
            p[0] += v * a * math.cos(p[2]) * dt
            p[1] += v * a * math.sin(p[2]) * dt
        dock.add_odom(t, *odo)
        if t >= next_scan:
            queue.append((t, cast(pose, walls, rng, noise)))
            next_scan += 1 / 7
        while queue and queue[0][0] + 0.1 <= t:                               # 스캔은 0.1 s 늦게 도착
            dock.add_scan(*queue.pop(0))
        a, b, done = dock.step(t, v, w)
        cmd.append((a, b))
        closest = min(closest, -pose[0] - 0.075)
        if done is not None:
            return done, (-pose[0] - 0.075 - 0.15, pose[1], math.degrees(pose[2])), t, dock, closest
    return None, None, 180, dock, closest


def clip(x, m):
    return max(-m, min(m, x))


@pytest.mark.parametrize('width', [0.08, 0.2, 0.4])
def test_docks_accurately(width):
    rng = np.random.default_rng(int(width * 100))
    for seed in range(12):
        start = (-rng.uniform(0.45, 0.85), rng.uniform(-0.15, 0.15), math.radians(rng.uniform(-15, 15)))
        ok, err, t, dock, closest = simulate(seed, width, start)
        assert ok, (seed, start, dock.message, dock.state)
        assert abs(err[0]) < 0.015 and abs(err[1]) < 0.02 and abs(err[2]) < 3.0, (seed, start, err)
        assert closest > 0.12                                                 # 목표보다 3 cm 넘게 파고들지 않는다


def test_single_scan_center_is_stable():
    rng = np.random.default_rng(3)
    walls = box(0.0, 0.0, 0.25, 0.15) + [((1.0, -3), (1.0, 3))]
    y = [ObjectDock().detect(cast((-0.225, 0.0, 0.0), walls, rng, 0.005))[1] for _ in range(200)]
    assert max(map(abs, y)) < 0.02


def test_no_object():
    ok, _, _, dock, _ = simulate(0, 1.5, (-0.6, 0.0, 0.0))                     # 폭 1.5 m 벽은 물체가 아니다
    assert ok is False
    assert '찾지 못함' in dock.message
