"""차가 어디에 있는지 모를 때, 라이다 한 바퀴를 저장 지도 전체와 비교해 위치 후보를 찾는다 (ROS 없음).

1. 거칠게: 방향 3 도마다 라이다 점을 돌려, 지도 전체 (10 cm 칸) 에서 '점이 벽에 닿는 정도'를 한꺼번에 계산 (FFT 상관)
2. 자세히: 점수가 높은 곳 둘레를 5 cm 칸 지도로 다듬고, 벽을 뚫고 지나가는 광선이 많으면 감점
비슷하게 생긴 곳이 여럿이면 후보도 여럿 나온다. 어느 것이 맞는지는 사람이 고른다.
"""
import math

import cv2
import numpy as np

MAX_RANGE = 10.0                    # m, 이보다 먼 점은 방향 오차에 민감해 쓰지 않는다
MIN_POINTS = 40
MIN_SCORE = 0.35                    # 이보다 낮으면 후보로 보여 주지 않는다
HERE_OK = 0.6                       # 켤 때 확인: 지금 위치에서 이만큼 맞으면 지도 전체를 뒤지지 않고 통과
SURE_SCORE, SURE_RATIO = 0.55, 0.8  # 1 등이 이만큼 높고 2 등이 이 비율보다 낮아야 '확실함'


def turn(d):
    return (d + math.pi) % (2 * math.pi) - math.pi


def thin(points, cell=0.1):
    """가까운 벽에 점이 몰리지 않게 칸마다 하나만 남기고, 먼 점을 뺀다."""
    p = np.asarray(points, dtype=np.float32).reshape(-1, 2)
    p = p[np.hypot(p[:, 0], p[:, 1]) <= MAX_RANGE]
    _, i = np.unique(np.floor(p / cell).astype(np.int32), axis=0, return_index=True)
    return p[np.sort(i)]


class Locator:
    """a: 칸 값 (-1 모름, 0 빈 곳 ~ 100 벽), 0 행이 아래."""

    def __init__(self, a, res, ox, oy):
        self.res, self.ox, self.oy = res, ox, oy
        a = np.asarray(a)
        self.wall, self.free = a >= 65, (a >= 0) & (a < 25)
        if not self.wall.any() or not self.free.any():
            raise ValueError('지도에 벽이나 빈 곳이 없습니다')
        self.dist = cv2.distanceTransform((~self.wall).astype(np.uint8), cv2.DIST_L2, 5) * res
        self.fine = np.exp(-self.dist ** 2 / (2 * 0.10 ** 2)).astype(np.float32)

    def cells(self, x, y):
        """좌표 -> (행, 열, 지도 안인지). 지도 밖은 0 으로 막아 둔다."""
        c, r = np.floor((x - self.ox) / self.res).astype(np.int32), np.floor((y - self.oy) / self.res).astype(np.int32)
        ok = (r >= 0) & (c >= 0) & (r < self.wall.shape[0]) & (c < self.wall.shape[1])
        return np.where(ok, r, 0), np.where(ok, c, 0), ok

    def fit(self, poses, p):
        """자세마다 점이 벽에 닿는 정도의 평균 (0~1). poses: (N, 3)."""
        c, s = np.cos(poses[:, 2:3]), np.sin(poses[:, 2:3])
        r, q, ok = self.cells(poses[:, 0:1] + c * p[:, 0] - s * p[:, 1], poses[:, 1:2] + s * p[:, 0] + c * p[:, 1])
        return (self.fine[r, q] * ok).mean(1)

    def through(self, pose, p):
        """벽을 뚫고 지나가는 광선의 비율. 끝점 30 cm 앞까지만 본다."""
        n = np.hypot(p[:, 0], p[:, 1])
        t = np.arange(0.2, MAX_RANGE, self.res, dtype=np.float32)
        a = pose[2] + np.arctan2(p[:, 1], p[:, 0])[:, None]
        r, q, ok = self.cells(pose[0] + t * np.cos(a), pose[1] + t * np.sin(a))
        return float((self.wall[r, q] & ok & (t < n[:, None] - 0.3)).any(1).mean())

    def refine(self, pose, p, xy=0.1, ang=math.radians(3), rounds=5):
        """pose 둘레를 좁혀 가며 가장 잘 맞는 자세를 찾는다."""
        best = np.array(pose, dtype=np.float64)
        k = np.linspace(-1, 1, 5)
        grid = np.stack(np.meshgrid(k, k, k, indexing='ij'), -1).reshape(-1, 3)
        for _ in range(rounds):
            tries = best + grid * [xy, xy, ang]
            best = tries[int(np.argmax(self.fit(tries, p)))]
            xy, ang = xy / 2, ang / 2
        return best

    def score(self, pose, p):
        return float(self.fit(np.asarray(pose, dtype=np.float64)[None], p)[0]) * (1.0 - self.through(pose, p))

    def search(self, points, keep=5):
        """[(x, y, yaw, 점수)] 를 점수가 높은 순서로."""
        p = thin(points)
        if len(p) < MIN_POINTS:
            raise ValueError('라이다에 보이는 것이 너무 적습니다')
        k = max(1, int(round(0.1 / self.res)))
        res = self.res * k
        h, w = (n // k * k for n in self.wall.shape)
        h, w = max(h, k), max(w, k)

        def pool(a):
            return a[:h, :w].reshape(h // k, k, w // k, k).max((1, 3))
        like = pool(np.exp(-self.dist ** 2 / (2 * 0.20 ** 2)).astype(np.float32))
        free = pool(self.free)
        far = int(MAX_RANGE / res) + 2
        big = np.zeros([cv2.getOptimalDFTSize(n + far) for n in like.shape], np.float32)
        big[:like.shape[0], :like.shape[1]] = like
        spectrum = cv2.dft(big)
        found = []
        for yaw in np.arange(-math.pi, math.pi, math.radians(3)):
            c, s = math.cos(yaw), math.sin(yaw)
            col = np.round((c * p[:, 0] - s * p[:, 1]) / res).astype(int) % big.shape[1]
            row = np.round((s * p[:, 0] + c * p[:, 1]) / res).astype(int) % big.shape[0]
            mark = np.zeros_like(big)
            np.add.at(mark, (row, col), 1.0 / len(p))
            m = cv2.idft(cv2.mulSpectrums(spectrum, cv2.dft(mark), 0, conjB=True), flags=cv2.DFT_SCALE | cv2.DFT_REAL_OUTPUT)
            m = np.where(free, m[:like.shape[0], :like.shape[1]], 0)
            top = np.argwhere((m == cv2.dilate(m, np.ones((5, 5)))) & (m > 0.3))
            v = m[top[:, 0], top[:, 1]]
            for i in np.argsort(-v)[:12]:
                found.append((float(v[i]), self.ox + (top[i, 1] + 0.5) * res, self.oy + (top[i, 0] + 0.5) * res, yaw))
        out = []
        for _, x, y, yaw in self.distinct(sorted(found, reverse=True), 40):
            pose = self.refine((x, y, yaw), p)
            out.append((self.score(pose, p), *pose))
        out = self.distinct(sorted(out, reverse=True), keep)
        return [(x, y, turn(yaw), v) for v, x, y, yaw in out if v >= max(MIN_SCORE, 0.6 * out[0][0])]

    def check(self, pose, points):
        """지금 믿고 있는 위치가 맞는지: ('ok' | 'bad' | 'unsure', 여기 점수, 더 잘 맞는 다른 곳 또는 None)."""
        p = thin(points)
        if len(p) < MIN_POINTS:
            return 'unsure', 0.0, None
        here = self.score(self.refine(pose, p, xy=0.2, ang=math.radians(8), rounds=6), p)
        if here >= HERE_OK:
            return 'ok', here, None
        found = self.search(points)
        if not found:
            return 'unsure', here, None
        best = found[0]
        if math.hypot(best[0] - pose[0], best[1] - pose[1]) < 0.5 and abs(turn(best[2] - pose[2])) < math.radians(20):
            return 'ok', here, None
        return ('bad' if best[3] >= here + 0.15 else 'unsure'), here, best

    @staticmethod
    def distinct(items, limit):
        """가까이 붙은 것 (40 cm, 20 도 안) 은 점수가 높은 하나만."""
        out = []
        for v, x, y, yaw in items:
            if all(math.hypot(x - q[1], y - q[2]) > 0.4 or abs(turn(yaw - q[3])) > math.radians(20) for q in out):
                out.append((v, x, y, yaw))
                if len(out) == limit:
                    break
        return out


def is_sure(found):
    return bool(found) and found[0][3] >= SURE_SCORE and (len(found) == 1 or found[1][3] < SURE_RATIO * found[0][3])
