#!/usr/bin/env python3
"""dd 로봇의 외형 메시(OBJ)를 생성한다.

사용법:  python3 make_robot_meshes.py <dd_description/meshes 경로>

만드는 것: body.obj, wheel.obj, caster.obj, lidar.obj, dd.mtl(색/재질)

원칙
  - 치수는 dd.urdf 의 충돌(collision) 형상과 같다: 몸체 0.5x0.3x0.15, 바퀴 r=0.075 폭 0.05,
    캐스터 r=0.03, 라이다는 base_link 기준 (0.25, 0, 0.16).
  - 라이다 스캔 평면(base_link z=0.16)보다 높은 부품을 만들지 않는다.
    (라이다는 로봇 자신의 외형도 보기 때문에, 높으면 자기 몸이 장애물로 찍힌다)
  - 각 메시의 좌표는 해당 링크 좌표계 그대로다 (URDF에서 origin 없이 쓴다).
"""
import math
import os
import sys

import numpy as np

# 이름: (색 Kd, 반사 Ks, 광택 Ns, 발광 Ke)
MATERIALS = {
    'shell':       ((0.93, 0.47, 0.04), 0.35, 120, None),   # 상부 덮개: 주황
    'hull':        ((0.10, 0.10, 0.11), 0.25, 60, None),    # 하부 차체: 짙은 회색
    'deck':        ((0.06, 0.06, 0.07), 0.40, 150, None),   # 상판: 검정 아노다이징
    'black':       ((0.02, 0.02, 0.02), 0.10, 20, None),
    'rubber':      ((0.03, 0.03, 0.03), 0.05, 8, None),     # 범퍼
    'tire':        ((0.035, 0.035, 0.038), 0.06, 10, None),
    'alloy':       ((0.72, 0.73, 0.76), 0.90, 250, None),   # 휠
    'metal':       ((0.55, 0.56, 0.58), 0.80, 200, None),
    'chrome':      ((0.80, 0.81, 0.84), 1.00, 400, None),   # 볼 캐스터
    'brass':       ((0.78, 0.60, 0.22), 0.80, 200, None),   # 충전 단자
    'glass':       ((0.02, 0.03, 0.05), 1.00, 500, None),   # 센서 창
    'lidar_body':  ((0.13, 0.13, 0.15), 0.40, 120, None),
    'estop_red':   ((0.80, 0.03, 0.03), 0.50, 120, None),
    'estop_yel':   ((0.95, 0.80, 0.05), 0.30, 80, None),
    'light_white': ((1.0, 1.0, 0.92), 0.2, 50, (1.0, 1.0, 0.9)),
    'light_red':   ((0.9, 0.05, 0.03), 0.2, 50, (0.9, 0.05, 0.03)),
    'light_green': ((0.1, 0.9, 0.2), 0.2, 50, (0.1, 0.9, 0.2)),
}

ROT_Z_TO_Y = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float)   # (x,y,z) -> (x,-z,y)
ROT_Z_TO_X = np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]], float)   # (x,y,z) -> (z,y,-x)


class Mesh:
    """정점/법선/면을 모아 OBJ로 쓴다. 면은 재질별로 묶는다."""

    def __init__(self):
        self.v, self.n, self.groups = [], [], {}

    def _add(self, mat, verts, normals, faces, xf=None):
        if xf is not None:
            rot, t = xf
            verts, normals = verts @ rot.T + np.asarray(t, float), normals @ rot.T
        base = len(self.v) + 1
        self.v += verts.tolist()
        self.n += normals.tolist()
        self.groups.setdefault(mat, []).extend((faces + base).tolist())

    def grid(self, mat, pts, wrap=False, away=None, toward=None, along=None, xf=None):
        """격자 점들(R x C x 3)을 면으로 잇는다.

        wrap: 열 방향으로 닫힌 고리. 같은 행/열을 두 번 넣으면 그 자리가 각진 모서리가 된다.
        away/toward/along: 겉면 방향 지정 (한 점에서 멀어지는 쪽 / 가까워지는 쪽 / 주어진 방향).
        """
        pts = np.asarray(pts, float)
        rows, cols = pts.shape[:2]
        v = pts.reshape(-1, 3)
        idx = np.arange(rows * cols).reshape(rows, cols)
        jn = np.arange(cols) if wrap else np.arange(cols - 1)
        a = idx[:-1][:, jn]
        b = idx[:-1][:, (jn + 1) % cols]
        c = idx[1:][:, (jn + 1) % cols]
        d = idx[1:][:, jn]
        faces = np.concatenate([np.stack([a, b, c], -1).reshape(-1, 3),
                                np.stack([a, c, d], -1).reshape(-1, 3)])
        fn = np.cross(v[faces[:, 1]] - v[faces[:, 0]], v[faces[:, 2]] - v[faces[:, 0]])
        keep = np.linalg.norm(fn, axis=1) > 1e-14              # 넓이 0인 면 제거
        faces, fn = faces[keep], fn[keep]
        cen = v[faces].mean(1)
        if away is not None:
            ref = cen - np.asarray(away, float)
        elif toward is not None:
            ref = np.asarray(toward, float) - cen
        else:
            ref = np.broadcast_to(np.asarray(along, float), cen.shape)
        if (fn * ref).sum() < 0:                               # 뒤집혀 있으면 바로잡는다
            faces, fn = faces[:, ::-1], -fn
        vn = np.zeros_like(v)
        for k in range(3):
            np.add.at(vn, faces[:, k], fn)                     # 이웃 면 평균 = 부드러운 음영
        ln = np.linalg.norm(vn, axis=1, keepdims=True)
        vn = np.where(ln > 1e-14, vn / np.maximum(ln, 1e-14), [0, 0, 1])
        self._add(mat, v, vn, faces, xf)

    def cap(self, mat, ring, along, xf=None):
        """닫힌 고리(N x 3)를 평평한 면으로 막는다."""
        ring = np.asarray(ring, float)
        n = len(ring)
        v = np.vstack([ring, ring.mean(0)])
        j = np.arange(n)
        faces = np.stack([np.full(n, n), j, (j + 1) % n], -1)
        nrm = np.cross(v[faces[0, 1]] - v[n], v[faces[0, 2]] - v[n])
        along = np.asarray(along, float)
        if nrm @ along < 0:
            faces = faces[:, ::-1]
        self._add(mat, v, np.tile(along / np.linalg.norm(along), (n + 1, 1)), faces, xf)

    def box(self, mat, x0, x1, y0, y1, z0, z1):
        c = [(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2]
        X, Y, Z = (x0, x1), (y0, y1), (z0, z1)
        for axis in range(3):
            for side in (0, 1):
                q = np.zeros((2, 2, 3))
                for i in (0, 1):
                    for j in (0, 1):
                        p = [0, 0, 0]
                        p[axis] = (X, Y, Z)[axis][side]
                        o = [k for k in range(3) if k != axis]
                        p[o[0]], p[o[1]] = (X, Y, Z)[o[0]][i], (X, Y, Z)[o[1]][j]
                        q[i, j] = p
                self.grid(mat, q, away=c)

    def revolve(self, mat, profile, seg=48, xf=None, away=None, along=None, rfun=None, zfun=None):
        """(r, z) 단면을 z축 둘레로 돌린다. rfun/zfun(i, theta)로 각도마다 모양을 바꿀 수 있다."""
        th = np.linspace(0, 2 * math.pi, seg, endpoint=False)
        pts = np.zeros((len(profile), seg, 3))
        for i, (r, z) in enumerate(profile):
            rr = r if rfun is None else rfun(i, th)
            zz = z if zfun is None else zfun(i, th)
            pts[i, :, 0], pts[i, :, 1], pts[i, :, 2] = rr * np.cos(th), rr * np.sin(th), zz
        if away is None and along is None:
            zs = [z for _, z in profile]
            away = (0, 0, (min(zs) + max(zs)) / 2)
        self.grid(mat, pts, wrap=True, away=away, along=along, xf=xf)

    def cyl(self, mat, center, axis, r, z0, z1, seg=24):
        """막힌 원기둥. axis: 'x' | 'y' | 'z', z0~z1 은 축 방향 범위."""
        rot = {'x': ROT_Z_TO_X, 'y': ROT_Z_TO_Y, 'z': np.eye(3)}[axis]
        self.revolve(mat, [(0, z0), (r, z0), (r, z0), (r, z1), (r, z1), (0, z1)], seg,
                     xf=(rot, center))

    def write(self, path):
        with open(path, 'w') as f:
            f.write('# generated by make_robot_meshes.py\nmtllib dd.mtl\n')
            for v in self.v:
                f.write('v %.5f %.5f %.5f\n' % tuple(v))
            for n in self.n:
                f.write('vn %.4f %.4f %.4f\n' % tuple(n))
            for mat, faces in self.groups.items():
                f.write(f'g {mat}\nusemtl {mat}\n')
                for a, b, c in faces:
                    f.write(f'f {a}//{a} {b}//{b} {c}//{c}\n')
        print(f'{os.path.basename(path):12s} 정점 {len(self.v):6d}  면 {sum(map(len, self.groups.values())):6d}')


def write_mtl(path):
    with open(path, 'w') as f:
        for name, (kd, ks, ns, ke) in MATERIALS.items():
            f.write(f'newmtl {name}\nKa %.3f %.3f %.3f\nKd %.3f %.3f %.3f\n' % (kd + kd))
            f.write(f'Ks {ks:.2f} {ks:.2f} {ks:.2f}\nNs {ns}\n')
            if ke:
                f.write('Ke %.3f %.3f %.3f\n' % ke)
            f.write('d 1.0\nillum 2\n\n')


# ------------------------------------------------------------------ 몸체
def rrect(lx, ly, r, seg=6, cx=0.0):
    """모서리가 둥근 사각형 둘레. 반환: 점(N x 2), 바깥 방향(N x 2). 반시계 방향."""
    pts, nrm = [], []
    for k, (sx, sy) in enumerate([(1, 1), (-1, 1), (-1, -1), (1, -1)]):
        for a in np.linspace(k * math.pi / 2, (k + 1) * math.pi / 2, seg + 1):
            n = (math.cos(a), math.sin(a))
            pts.append((cx + sx * (lx / 2 - r) + r * n[0], sy * (ly / 2 - r) + r * n[1]))
            nrm.append(n)
    return np.array(pts), np.array(nrm)


def ring(outline, z, off=0.0):
    p, n = outline
    q = p + n * np.reshape(off, (-1, 1)) if np.ndim(off) else p + n * off
    return np.column_stack([q, np.full(len(q), z)])


def make_body():
    m = Mesh()
    LX, LY, R = 0.5, 0.3, 0.04
    body = rrect(LX, LY, R)
    cen = (0, 0, 0.075)

    # 하부 차체 (짙은 회색): 바닥 모서리는 살짝 깎는다
    m.grid('hull', [ring(body, 0.0, -0.008), ring(body, 0.008), ring(body, 0.058)], wrap=True, away=cen)
    m.cap('hull', ring(body, 0.0, -0.008), (0, 0, -1))
    # 상/하부 사이의 검은 이음선 (3mm 들어간 홈)
    m.grid('black', [ring(body, 0.058), ring(body, 0.058, -0.003)], wrap=True, along=(0, 0, 1))
    m.grid('black', [ring(body, 0.058, -0.003), ring(body, 0.064, -0.003)], wrap=True, away=cen)
    m.grid('black', [ring(body, 0.064, -0.003), ring(body, 0.064)], wrap=True, along=(0, 0, -1))
    # 상부 덮개 (주황): 윗모서리를 반지름 2cm로 둥글게
    rf = 0.02
    rings = [ring(body, 0.064), ring(body, 0.13)]
    rings += [ring(body, 0.13 + rf * math.sin(a), -rf * (1 - math.cos(a)))
              for a in np.linspace(0, math.pi / 2, 8)[1:]]
    m.grid('shell', rings, wrap=True, away=cen)
    m.cap('shell', rings[-1], (0, 0, 1))

    # 상판 (검정) + 나사 4개 + 상태 표시등
    dcx = -0.045
    deck = rrect(0.33, 0.2, 0.02, cx=dcx)
    drings = [ring(deck, 0.15), ring(deck, 0.1525), ring(deck, 0.154, -0.0015)]
    m.grid('deck', drings, wrap=True, away=(dcx, 0, 0.15))
    m.cap('deck', drings[-1], (0, 0, 1))
    for sx in (-1, 1):
        for sy in (-1, 1):
            m.cyl('metal', (dcx + sx * 0.145, sy * 0.08, 0), 'z', 0.004, 0.154, 0.1552, seg=12)
    m.cyl('light_green', (dcx - 0.12, 0.0, 0), 'z', 0.006, 0.154, 0.1556, seg=16)

    # 앞/뒤 고무 범퍼: 바퀴 자리를 피해서 앞뒤로만 두른다
    def bumper(sign):
        path, nrm = [(0.10, -0.15), (0.16, -0.15)], [(0, -1), (0, -1)]
        for k, (sx, sy) in ((3, (1, -1)), (0, (1, 1))):
            for a in np.linspace(k * math.pi / 2, (k + 1) * math.pi / 2, 9):
                nrm.append((math.cos(a), math.sin(a)))
                path.append((sx * (LX / 2 - R) + R * nrm[-1][0], sy * (LY / 2 - R) + R * nrm[-1][1]))
        path += [(0.16, 0.15), (0.10, 0.15)]
        nrm += [(0, 1), (0, 1)]
        p, n = np.array(path) * (sign, 1), np.array(nrm) * (sign, 1)
        taper = np.ones(len(p))
        taper[[0, -1]] = 0.0                                   # 양 끝은 차체에 붙인다
        prof = [(0.0, 0.012), (0.6, 0.014), (1.0, 0.020), (1.0, 0.038), (0.6, 0.044), (0.0, 0.046)]
        m.grid('rubber', [ring((p, n), z, 0.010 * t * taper) for t, z in prof], away=(0, 0, 0.03))
    bumper(1)
    bumper(-1)

    # 앞: 전조등 2개 + 가운데 센서 창
    for s in (-1, 1):
        y0, y1 = sorted((s * 0.040, s * 0.110))
        m.box('black', 0.2495, 0.2515, y0, y1, 0.080, 0.115)
        y0, y1 = sorted((s * 0.046, s * 0.104))
        m.box('light_white', 0.2515, 0.2530, y0, y1, 0.086, 0.109)
    m.box('glass', 0.2495, 0.2520, -0.034, 0.034, 0.080, 0.115)

    # 뒤: 후미등 2개 + 비상정지 버튼 + 충전 단자
    for s in (-1, 1):
        y0, y1 = sorted((s * 0.060, s * 0.105))
        m.box('light_red', -0.2525, -0.2495, y0, y1, 0.090, 0.110)
        y0, y1 = sorted((s * 0.020, s * 0.050))
        m.box('brass', -0.2515, -0.2495, y0, y1, 0.070, 0.080)
    m.cyl('estop_yel', (0, 0, 0.105), 'x', 0.020, -0.256, -0.2495, seg=28)
    m.cyl('estop_red', (0, 0, 0.105), 'x', 0.015, -0.268, -0.256, seg=28)

    for s in (-1, 1):
        # 옆면 통풍구 (뒤쪽)
        y0, y1 = sorted((s * 0.1495, s * 0.1512))
        for k in range(4):
            m.box('black', -0.21, -0.12, y0, y1, 0.085 + k * 0.009, 0.089 + k * 0.009)
        # 바퀴 위 흙받이: 바퀴 축 둘레의 둥근 판
        ri, ro, ya, yb = 0.082, 0.088, s * 0.15, s * 0.202
        ym = (ya + yb) / 2
        phis = np.linspace(math.radians(22), math.radians(158), 25)
        arc = lambda r, y: np.array([[r * math.cos(p), y, r * math.sin(p)] for p in phis])
        m.grid('hull', [arc(ro, ya), arc(ro, yb)], away=(0, ym, 0))
        m.grid('hull', [arc(ri, ya), arc(ri, yb)], toward=(0, ym, 0))
        m.grid('hull', [arc(ro, yb), arc(ri, yb)], along=(0, s, 0))
        for k in (0, -1):
            end = [[arc(ro, ya)[k], arc(ro, yb)[k]], [arc(ri, ya)[k], arc(ri, yb)[k]]]
            m.grid('hull', end, away=(0, ym, 0.085))
    return m


# ------------------------------------------------------------------ 바퀴
def make_wheel():
    """바퀴: 트레드가 있는 타이어 + 5-스포크 휠. 만들 때는 z축이 차축, 마지막에 y축으로 돌린다."""
    m = Mesh()
    xf = (ROT_Z_TO_Y, (0, 0, 0))
    R, HW, PITCH = 0.075, 0.018, 30                            # 반지름, 트레드 반폭, 트레드 무늬 수

    # 타이어 단면: 한쪽 비드 -> 옆면 -> 어깨 -> 트레드 -> 반대쪽
    side = [(0.050, 0.0210), (0.056, 0.0245), (0.066, 0.0250), (0.0715, 0.0235), (0.0742, 0.0200)]
    tread_z = np.arange(-HW, HW + 1e-9, 0.002)
    profile = [(r, -z) for r, z in side] + [(R, z) for z in tread_z] + [(r, z) for r, z in side[::-1]]
    n_side = len(side)

    def tire_r(i, th):
        r, z = profile[i]
        if not n_side <= i < n_side + len(tread_z):
            return r
        r = r - 0.0006 * (z / HW) ** 2                         # 가운데가 살짝 볼록
        u = th * PITCH / (2 * math.pi) + 0.9 * abs(z) / HW     # V자(쉐브론) 무늬
        groove = ((u % 1.0) < 0.28) & (abs(z) > 0.004)
        groove |= 0.0055 < abs(z) < 0.0075                     # 둘레 방향 세로 홈
        return np.where(groove, r - 0.0028, r)

    m.revolve('tire', profile, seg=360, xf=xf, away=(0, 0, 0), rfun=tire_r)

    # 휠: 양쪽 면. 스포크 5개가 솟고 그 사이는 들어간다
    radial = [0.050, 0.0485, 0.046, 0.044] + list(np.linspace(0.042, 0.019, 9)) + [0.018, 0.012, 0.0]
    for s in (-1, 1):
        def rim_z(i, th, s=s):
            r = radial[i]
            if i < 4:
                return np.full_like(th, s * (0.0210, 0.0235, 0.0235, 0.0190)[i])
            if i >= 13:
                return np.full_like(th, s * (0.0180, 0.0195, 0.0200)[i - 13])
            spoke = np.clip(np.cos(5 * th), 0, 1) ** 0.5
            edge = max(math.sin(math.pi * (0.042 - r) / (0.042 - 0.019)), 0.0) ** 0.5   # 양 끝은 낮게
            return s * (0.0100 + 0.0075 * spoke * max(edge, 0.35))
        m.revolve('alloy', [(r, 0) for r in radial], seg=180, xf=xf, along=(0, 0, s), zfun=rim_z)
        for k in range(5):                                     # 휠 너트
            a = 2 * math.pi * (k + 0.5) / 5
            cx, cy = 0.0095 * math.cos(a), 0.0095 * math.sin(a)
            z0, z1 = sorted((s * 0.0190, s * 0.0212))
            m.revolve('metal', [(0, z0), (0.0022, z0), (0.0022, z0), (0.0022, z1), (0.0022, z1), (0, z1)],
                      seg=8, xf=(ROT_Z_TO_Y, ROT_Z_TO_Y @ np.array([cx, cy, 0.0])))
    return m


# ------------------------------------------------------------------ 캐스터, 라이다
def make_caster():
    """볼 캐스터. 링크 원점 = 공의 중심 (바닥에서 0.03, 차체 바닥까지 0.045)."""
    m = Mesh()
    lat = np.linspace(-math.pi / 2, math.pi / 2, 17)
    m.revolve('chrome', [(0.03 * math.cos(a), 0.03 * math.sin(a)) for a in lat], seg=32)
    m.revolve('hull', [(0.0, 0.045), (0.040, 0.045), (0.040, 0.045), (0.040, 0.041), (0.040, 0.041),
                       (0.036, 0.041), (0.036, 0.041), (0.036, 0.020), (0.031, 0.012), (0.029, 0.012)],
              seg=32, away=(0, 0, 0.03))
    return m


def make_lidar():
    """2D 라이다. 링크 원점 = 측정 중심. 반지름을 최소 측정거리(5cm)보다 작게 둔다."""
    m = Mesh()
    m.revolve('black', [(0.0, -0.010), (0.036, -0.010), (0.036, -0.010), (0.036, -0.006),
                        (0.033, -0.004), (0.031, -0.004)], seg=40, away=(0, 0, -0.02))
    m.revolve('glass', [(0.0310, -0.004), (0.0310, 0.010)], seg=40, away=(0, 0, 0))
    m.revolve('lidar_body', [(0.0312, 0.010), (0.0312, 0.017), (0.0295, 0.0195), (0.014, 0.0208),
                             (0.0, 0.021)], seg=40, away=(0, 0, 0))
    m.cyl('metal', (0, 0, 0), 'z', 0.008, 0.0205, 0.0218, seg=16)
    return m


def main():
    out = sys.argv[1]
    os.makedirs(out, exist_ok=True)
    write_mtl(os.path.join(out, 'dd.mtl'))
    for name, fn in [('body', make_body), ('wheel', make_wheel), ('caster', make_caster),
                     ('lidar', make_lidar)]:
        fn().write(os.path.join(out, name + '.obj'))


if __name__ == '__main__':
    main()
