"""가르친 자리에 정위치: 작업 위치에서 저장한 라이다 모양과 지금 모양을 맞춰 같은 자리, 같은 방향으로 선다.

저장: ros2 run dd_mission record_table <번호> --dock   (dock_<번호>.npz)
책상 다리, 벽, 서랍장처럼 움직이지 않는 것이 주변에 있으면 된다. 무엇인지 알 필요가 없다.
같은 라이다로 저장하고 맞추므로 라이다의 치우침은 서로 지워진다.

움직이는 순서와 완료 판정은 object_dock 과 같다. 가르친 자리 앞 (half_length + target_gap) 에 물체가 있다고 보면
'물체 앞에 서기' 와 '가르친 자리에 서기' 가 같은 문제가 된다.
"""
import math

import numpy as np

from dd_mission.object_dock import ObjectDock, wrap

REF_RANGE = 3.0              # 이 안의 점만 쓴다 [m]


def transform(p, pose):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.stack([pose[0] + c * p[:, 0] - s * p[:, 1], pose[1] + s * p[:, 0] + c * p[:, 1]], axis=1)


def thin(p, cell=0.02):
    """가까운 물체에 점이 몰리지 않게 칸마다 평균 하나만 남긴다."""
    _, inv, n = np.unique(np.floor(p / cell).astype(int), axis=0, return_inverse=True, return_counts=True)
    inv = inv.reshape(-1)
    return np.stack([np.bincount(inv, p[:, i]) / n for i in (0, 1)], axis=1)


def nearest(a, b):
    """a 의 각 점에서 가장 가까운 b 의 (번호, 거리)."""
    d2 = (a[:, None, 0] - b[None, :, 0]) ** 2 + (a[:, None, 1] - b[None, :, 1]) ** 2
    k = d2.argmin(axis=1)
    return k, np.sqrt(d2[np.arange(len(a)), k])


def normals(p):
    """점마다 주변 8 cm 점들로 구한 면의 수직 방향과, 직선 위의 점인지."""
    d2 = (p[:, None, 0] - p[None, :, 0]) ** 2 + (p[:, None, 1] - p[None, :, 1]) ** 2
    out, flat = np.zeros_like(p), np.zeros(len(p), bool)
    for i in range(len(p)):
        q = p[d2[i] < 0.08 ** 2]
        if len(q) >= 4:
            w, v = np.linalg.eigh(np.cov(q.T))
            out[i], flat[i] = v[:, 0], w[0] < 0.1 * w[1]
    return out, flat


class TeachDock(ObjectDock):

    USE_HINT = True

    def load(self, points):
        """가르친 자리에서 본 점들 (그 자리의 base 좌표)."""
        p = np.asarray(points, float)
        ref = thin(p[np.hypot(p[:, 0], p[:, 1]) < REF_RANGE])
        n, flat = normals(ref)
        k = np.linspace(0, len(ref) - 1, min(len(ref), 220)).astype(int)      # Pi 에서 스캔마다 돌 수 있게 줄인다
        self.ref, self.ref_n, self.flat = ref[k], n[k], flat[k]

    def match(self, cur, pose, gates=(0.25, 0.15, 0.08, 0.05, 0.05, 0.04, 0.04)):
        """ICP: 가르친 자리의 pose (지금 base 기준) 를 다듬는다 -> (pose, 맞은 비율)."""
        pose = np.array(pose, float)
        for g in gates:
            r = transform(self.ref, pose)
            k, d = nearest(r, cur)
            ok = d < g
            if ok.sum() < 20:
                return pose, 0.0
            e = cur[k[ok]] - r[ok]
            arm = r[ok] - pose[:2]
            c, s = math.cos(pose[2]), math.sin(pose[2])
            n = self.ref_n[ok] @ np.array([[c, s], [-s, c]])
            f = self.flat[ok]
            jx = np.stack([np.ones(len(e)), np.zeros(len(e)), -arm[:, 1]], axis=1)
            jy = np.stack([np.zeros(len(e)), np.ones(len(e)), arm[:, 0]], axis=1)
            # 면 위의 점은 수직 방향으로만, 다리 같은 점은 두 방향 모두 맞춘다
            a = np.concatenate([jx[f] * n[f, :1] + jy[f] * n[f, 1:], jx[~f], jy[~f]])
            b = np.concatenate([(e[f] * n[f]).sum(axis=1), e[~f, 0], e[~f, 1]])
            pose = pose + np.linalg.solve(a.T @ a + 1e-6 * np.eye(3), a.T @ b)
        _, d = nearest(transform(self.ref, pose), cur)
        return pose, float((d < 0.03).mean())

    def search(self, cur):
        """처음 한 번: 앞뒤 -0.2 ~ 0.7 m, 좌우 0.3 m, 20° 안에서 가장 잘 겹치는 자리."""
        n, cell = 140, 0.06
        grid = np.zeros((n, n))
        i = np.floor(cur / cell).astype(int) + n // 2
        i = i[((i >= 0) & (i < n)).all(axis=1)]
        grid[i[:, 0], i[:, 1]] = 1.0
        grid = np.maximum(grid, 0.5 * np.maximum.reduce([np.roll(grid, k, a) for k in (1, -1) for a in (0, 1)]))
        cand = []
        for yaw in np.radians((-20, -15, -10, -5, 0, 5, 10, 15, 20)):
            r = transform(self.ref[::2], (0.0, 0.0, yaw))
            for x in np.arange(-0.2, 0.71, 0.06):
                for y in np.arange(-0.3, 0.31, 0.06):
                    j = np.clip(np.floor((r + (x, y)) / cell).astype(int) + n // 2, 0, n - 1)
                    cand.append((grid[j[:, 0], j[:, 1]].mean(), x, y, yaw))
        cand.sort(reverse=True)
        return max((self.match(cur, c[1:]) for c in cand[:4]), key=lambda m: m[1])

    def detect(self, pts, near=None):
        if getattr(self, 'ref', None) is None:
            return None
        cur = thin(pts[np.hypot(pts[:, 0], pts[:, 1]) < REF_RANGE + 0.7], 0.025)
        if len(cur) < 30:
            return None
        ahead = self.c['half_length'] + self.c['target_gap']
        if near is None:
            pose, fit = self.search(cur)
        else:
            start = (near[0] - ahead * math.cos(near[2]), near[1] - ahead * math.sin(near[2]), near[2])
            pose, fit = self.match(cur, start, (0.10, 0.05, 0.04, 0.04))
        self.fit = fit
        if fit < self.c.get('min_fit', 0.55):
            return None
        return (pose[0] + ahead * math.cos(pose[2]), pose[1] + ahead * math.sin(pose[2]), wrap(pose[2]), fit)
