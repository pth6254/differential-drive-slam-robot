"""물체 앞 정위치 정차: 라이다로 물체 앞면을 찾고, 그 가운데를 정면으로 보며 정해진 간격에 선다.

ROS 를 쓰지 않는 계산 부분이다 (test/test_object_dock.py 가 모의 주행으로 시험). parking_controller 의 track:=object 가 쓴다.

물체: 앞면이 평평하고 라이다 높이(바닥에서 약 20 cm)보다 높아야 한다. 무엇인지는 구분하지 못하고 크기와 위치만 안다.

순서 (좌표는 모두 odom)
    ACQUIRE  멈춰서 새 스캔 여러 개의 중간값으로 물체 앞면의 중심과 방향을 구한다
    TURN_TO, DRIVE_TO, TURN_FACE   물체 정면 선 위의 준비 위치(앞면에서 pre_gap)로 가서 물체를 바라본다
    FINAL    정면 선을 따라 천천히 target_gap 까지 다가간다
    CHECK    멈춰서 다시 재고 거리, 좌우, 각도가 모두 맞으면 끝. 아니면 물러났다가 다시 (max_retries 번)
"""
import math
from collections import deque

import numpy as np

DEFAULTS = {
    'target_gap': 0.15,          # 로봇 앞면 ~ 물체 앞면 [m]
    'half_length': 0.075,        # 바퀴 축 ~ 로봇 앞면 [m]
    'pre_gap': 0.35,             # 준비 위치에서의 간격 [m]
    'width_min': 0.06,           # 물체로 볼 앞면 폭 [m]
    'width_max': 0.60,
    'search_range': 1.2,         # 처음 찾을 때 로봇 중심에서 이 안 [m]
    'search_angle_deg': 35.0,    # 처음 찾을 때 정면에서 좌우 이 각도 안
    'tol_dist': 0.010,           # 완료 판정: 거리 [m]
    'tol_lat': 0.015,            # 완료 판정: 좌우 [m]
    'tol_yaw_deg': 2.0,          # 완료 판정: 각도
    'scans': 7,                  # 멈춰서 잴 때 쓰는 스캔 수
    'v_max': 0.05,
    'w_max': 0.5,
    'max_retries': 3,
}


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def split_segments(pts, corner=0.015, jump=0.05):
    """각도 순서의 점들 -> 끊긴 곳과 모서리에서 나눈 직선 조각들."""
    if len(pts) == 0:
        return []
    cuts = np.where(np.hypot(*np.diff(pts, axis=0).T) > jump)[0] + 1
    out, stack = [], list(np.split(pts, cuts))
    while stack:
        s = stack.pop()
        if len(s) < 6:
            continue
        # 거리 잡음으로 평평한 면이 쪼개지지 않게 5점 평균으로 모서리를 찾는다
        p = np.pad(s, ((2, 2), (0, 0)), mode='edge')
        p = (p[:-4] + p[1:-3] + p[2:-2] + p[3:-1] + p[4:]) / 5
        d = p[-1] - p[0]
        length = math.hypot(*d)
        if length < 1e-6:
            continue
        off = np.abs(d[0] * (p[:, 1] - p[0, 1]) - d[1] * (p[:, 0] - p[0, 0])) / length
        k = int(np.argmax(off))
        if off[k] > corner and 2 < k < len(s) - 3:
            stack += [s[:k + 1], s[k:]]
        else:
            out.append(s)
    return out


def face_of(seg):
    """직선 조각 -> (중심 x, y, 로봇이 바라봐야 할 방향, 폭)."""
    m = seg.mean(axis=0)
    _, v = np.linalg.eigh(np.cov((seg - m).T))
    d = v[:, 1]
    t = (seg - m) @ d
    c = m + d * (t.max() + t.min()) / 2
    n = np.array([-d[1], d[0]])
    if n @ c < 0:                                    # 로봇에서 물체 쪽으로
        n = -n
    return float(c[0]), float(c[1]), math.atan2(n[1], n[0]), float(t.max() - t.min())


class ObjectDock:

    USE_HINT = False                                 # True: 한 번 찾은 뒤에는 그 근처만 본다 (teach_dock)

    def __init__(self, **cfg):
        self.c = {**DEFAULTS, **cfg}
        self.odoms = deque(maxlen=200)               # (t, x, y, yaw 연속값)
        self.reset()

    def reset(self):
        self.state = 'ACQUIRE'
        self.samples = []                            # 멈춘 뒤 잰 물체 (odom)
        self.obj = None                              # 물체 (odom): x, y, 바라볼 방향, 폭
        self.hint = None
        self.since = None
        self.still = None                            # 멈춘 시각
        self.retries = 0
        self.nudges = 0
        self.message = ''

    # ------------------------------------------------------------ 입력
    def add_odom(self, t, x, y, yaw):
        if self.odoms:
            yaw = self.odoms[-1][3] + wrap(yaw - self.odoms[-1][3])
        self.odoms.append((t, x, y, yaw))

    def odom_at(self, t):
        a = np.array(self.odoms)
        return [float(np.interp(t, a[:, 0], a[:, i])) for i in (1, 2, 3)]

    def detect(self, pts, near=None):
        """base 좌표 점들(각도 순서) -> 물체 앞면 (x, y, yaw, 폭) 또는 None. near: 예상 위치 (base)."""
        c = self.c
        pts = pts[(pts[:, 0] > 0.05) & (np.hypot(pts[:, 0], pts[:, 1]) < c['search_range'] + 0.3)]
        best = None
        for s in split_segments(pts):
            f = face_of(s)
            if not c['width_min'] <= f[3] <= c['width_max'] or abs(f[2]) > math.radians(50):
                continue
            if near is not None:
                cost = math.hypot(f[0] - near[0], f[1] - near[1])
                if cost > 0.12:
                    continue
            else:
                cost = math.hypot(f[0], f[1])
                if cost > c['search_range'] or abs(math.atan2(f[1], f[0])) > math.radians(c['search_angle_deg']):
                    continue
            if best is None or cost < best[0]:
                best = (cost, f)
        return best[1] if best else None

    def add_scan(self, t, pts):
        """스캔 하나. t 는 스캔 시각 (그때의 odom 으로 옮긴다). 찾은 물체를 base 좌표로 돌려준다."""
        if not self.odoms:
            return self.detect(pts)
        ox, oy, oyaw = self.odom_at(t)
        known = self.obj or self.hint
        near = self.to_base(known, (ox, oy, oyaw)) if known else None
        f = self.detect(pts, near)
        if f is None:
            return None
        cs, sn = math.cos(oyaw), math.sin(oyaw)
        w = (ox + cs * f[0] - sn * f[1], oy + sn * f[0] + cs * f[1], oyaw + f[2], f[3])
        if self.USE_HINT:
            self.hint = w
        if self.still is not None and t > self.still + 0.3:      # 완전히 멈춘 뒤의 스캔만 정밀 측정에 쓴다
            self.samples.append(w)
        elif self.obj and self.state == 'FINAL':                 # 움직이는 동안은 조금씩만 고친다
            o = self.obj
            self.obj = tuple(o[i] + 0.2 * (w[i] - o[i]) for i in range(2)) + (o[2] + 0.1 * wrap(w[2] - o[2]), o[3])
        return f

    @staticmethod
    def to_base(o, pose):
        dx, dy = o[0] - pose[0], o[1] - pose[1]
        cs, sn = math.cos(pose[2]), math.sin(pose[2])
        return cs * dx + sn * dy, -sn * dx + cs * dy, wrap(o[2] - pose[2]), o[3]

    def errors(self, pose=None):
        """지금 오차: (거리 오차 [m], 좌우 오차 [m, + 면 물체 중심이 왼쪽], 각도 오차 [rad]) 또는 None."""
        if not self.obj:
            return None
        x, y, th, _ = self.to_base(self.obj, pose or self.odoms[-1][1:])
        return (math.cos(th) * x + math.sin(th) * y - self.c['half_length'] - self.c['target_gap'],
                -math.sin(th) * x + math.cos(th) * y, th)

    # ------------------------------------------------------------ 제어
    def go(self, state):
        self.state, self.since, self.still, self.samples = state, None, None, []

    def turn(self, err):
        """제자리 회전 속도. 다 돌았으면 None."""
        if abs(err) < math.radians(0.8):
            return None
        return math.copysign(clamp(1.5 * abs(err), 0.08, self.c['w_max']), err)

    def settle(self, t, v, w):
        """멈춰서 scans 개를 모으면 중간값으로 obj 를 갱신하고 True. 못 찾으면 'lost'."""
        if self.still is None and abs(v) < 0.005 and abs(w) < 0.03:
            self.still = t
        if len(self.samples) >= self.c['scans']:
            a = np.array(self.samples)
            yaw0 = a[0, 2]
            yaws = [yaw0 + wrap(y - yaw0) for y in a[:, 2]]
            self.obj = (float(np.median(a[:, 0])), float(np.median(a[:, 1])), float(np.median(yaws)),
                        float(np.median(a[:, 3])))
            return True
        return 'lost' if t - self.since > 5.0 else False

    def step(self, t, v, w):
        """제어 한 번 -> (전진 속도, 회전 속도, 결과). 결과: None 진행 중 / True 성공 / False 실패."""
        c = self.c
        self.since = self.since if self.since is not None else t
        x, y, yaw = self.odoms[-1][1:]
        return getattr(self, 'st_' + self.state.lower())(t, v, w, x, y, yaw, c)

    def fail(self, msg):
        self.message = msg
        return 0.0, 0.0, False

    def st_acquire(self, t, v, w, x, y, yaw, c):
        got = self.settle(t, v, w)
        if got == 'lost':
            return self.fail('목표를 찾지 못함 (물체 또는 가르친 자리의 주변 모양)')
        if got:
            dist, lat, th = self.errors()
            if abs(lat) < 0.008 and abs(th) < math.radians(3) and dist > -0.005:
                self.go('FINAL')
            else:
                self.go('TURN_TO')
        return 0.0, 0.0, None

    def pre_point(self, c):
        ox, oy, oth, _ = self.obj
        d = c['half_length'] + c['pre_gap']
        return ox - d * math.cos(oth), oy - d * math.sin(oth)

    def st_turn_to(self, t, v, w, x, y, yaw, c):
        px, py = self.pre_point(c)
        if math.hypot(px - x, py - y) < 0.008:
            self.go('TURN_FACE')
            return 0.0, 0.0, None
        head = math.atan2(py - y, px - x)
        self.sign = 1.0 if abs(wrap(head - yaw)) <= math.pi / 2 else -1.0       # 가까운 쪽으로: 전진 또는 후진
        r = self.turn(wrap(head - yaw + (0.0 if self.sign > 0 else math.pi)))
        if r is None:
            self.go('DRIVE_TO')
        return 0.0, r or 0.0, None

    def st_drive_to(self, t, v, w, x, y, yaw, c):
        px, py = self.pre_point(c)
        ahead = self.sign * (math.cos(yaw) * (px - x) + math.sin(yaw) * (py - y))
        if ahead < 0.004:
            self.go('TURN_FACE')
            return 0.0, 0.0, None
        side = self.sign * (-math.sin(yaw) * (px - x) + math.cos(yaw) * (py - y))
        steer = clamp(1.5 * math.atan2(side, max(ahead, 0.08)), -0.3, 0.3)
        return self.sign * clamp(0.8 * ahead, 0.012, c['v_max']), steer, None

    def st_turn_face(self, t, v, w, x, y, yaw, c):
        r = self.turn(wrap(self.obj[2] - yaw))
        if r is None:
            self.nudges += 1
            self.go('ACQUIRE' if self.nudges <= 2 * c['max_retries'] + 2 else 'FINAL')
        return 0.0, r or 0.0, None

    def st_final(self, t, v, w, x, y, yaw, c):
        dist, lat, th = self.errors()
        if dist < 0.003:
            self.go('CHECK')
            return 0.0, 0.0, None
        speed = clamp(0.5 * dist, 0.010, c['v_max'])
        # 정면 선으로 부드럽게 붙는다. 끝에서는 방향만 맞춘다
        want = th + clamp(3.0 * lat, -0.25, 0.25) * clamp(dist / 0.08, 0.0, 1.0)
        return speed, clamp(1.2 * want, -0.3, 0.3), None

    def st_check(self, t, v, w, x, y, yaw, c):
        got = self.settle(t, v, w)
        if got == 'lost':
            return self.fail('목표 앞에서 목표를 놓침')
        if not got:
            return 0.0, 0.0, None
        dist, lat, th = self.errors()
        text = f'거리 {dist * 1000:+.0f} mm, 좌우 {lat * 1000:+.0f} mm, 각도 {math.degrees(th):+.1f}°'
        if abs(dist) < c['tol_dist'] and abs(lat) < c['tol_lat'] and abs(th) < math.radians(c['tol_yaw_deg']):
            self.message = f'오차 {text}'
            return 0.0, 0.0, True
        if self.retries >= c['max_retries']:
            return self.fail(f'{self.retries}번 다시 했지만 못 맞춤 ({text})')
        self.retries += 1
        self.message = f'다시 맞추기 {self.retries}: {text}'
        self.go('BACK')
        return 0.0, 0.0, None

    def st_back(self, t, v, w, x, y, yaw, c):
        """똑바로 물러난 뒤 처음부터 다시."""
        if self.errors()[0] >= c['pre_gap'] - c['target_gap']:
            self.go('ACQUIRE')
            return 0.0, 0.0, None
        return -c['v_max'], 0.0, None
