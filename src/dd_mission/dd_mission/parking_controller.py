"""실습 5: LiDAR + 엔코더(/odom) 정밀 주차.

    ros2 run dd_mission parking_controller --ros-args --params-file config/parking.yaml

평소에는 /cmd_vel 을 전혀 보내지 않는다. /park/start 가 오면 그때부터 제어하고,
PARKED / 실패 / /park/cancel 이면 Twist 0 을 보낸 뒤 발행을 멈춘다 (가이드 5.7).

인터페이스
    /park/start  (dd_interfaces/srv/Park)  주차 시작. 끝나면 응답 (success, final_distance, final_theta_deg, ...)
    /park/cancel (std_srvs/srv/Trigger)    즉시 정지
    /park/status (std_msgs/String, JSON)   10 Hz: phase, gap, theta, active
    /park/object (geometry_msgs/PoseStamped)  track:=object 일 때 보이는 물체 앞면의 중심과 방향 (base_footprint).
                                          멈춘 뒤에도 계속 나오므로 로봇팔이 남은 오차를 보정하는 데 쓸 수 있다

트랙 (파라미터 track)
    beginner : 정면 근접 정지. 로봇 앞면 ~ 테이블 면 간격이 target_gap(0.15 m) 가 되면 정지. 각도는 안 맞춤.
    expert   : 옆면 평행 주차. 로봇 왼쪽 옆면(바퀴 바깥) ~ 테이블 면 간격 target_gap, 차체를 면과 평행하게.
    object   : 물체 앞면의 가운데를 정면으로 보고 target_gap 에 선다. 거리, 좌우, 각도를 모두 맞춘다 (object_dock.py)
    teach    : 가르친 자리에 정위치. record_table <번호> --dock 으로 저장한 주변 모양에 맞춘다 (teach_dock.py)

거리 정의 (dd 로봇에 맞춘 것)
    가이드 예시는 '라이다 중심 ~ 면' 15 cm 지만 dd 는 라이다가 몸체 중심선 위에 있고 반폭이 0.20 m 라
    그대로 쓰면 테이블에 박힌다. 그래서 gap = (로봇 중심 ~ 면 거리) - half_width(옆) / half_length(앞).

측정: LiDAR ROI -> 직선 피팅(PCA + 이상점 제거) -> 오차(gap, theta) 정의 -> P 제어 -> 완료 판정(1.5 s 유지)
    ROI 점들은 base_footprint 좌표로 바꿔 쓴다 (laser_link 위치는 TF 에서 읽음).

숙련자 트랙 순서 (Standby 에서는 로봇이 테이블 면을 정면으로 보고 있다)
    WAIT_QUIET     Nav2(velocity_smoother, collision_monitor)가 /cmd_vel 발행을 멈출 때까지 대기 (명령 충돌 방지)
    FRONT_ALIGN    정면 면에 수직이 되게 제자리 회전 (LiDAR)
    FRONT_APPROACH 회전해도 모서리가 안 닿는 거리(rotate_distance)까지 직진 (LiDAR)
    TURN           오른쪽으로 90° 제자리 회전 (엔코더/odom) -> 테이블이 왼쪽 옆에 온다
    SIDE_ALIGN     옆 면과 평행하게 제자리 회전 (LiDAR, 가이드 1단계)
    SIDE_CORRECT   간격이 틀리면: 테이블 쪽으로 beta 회전 -> s 만큼 전/후진 -> 원래 방향으로 회전 (엔코더, 가이드 2단계)
                   전진/후진은 로봇이 테이블 면 가운데에 머물도록 고른다.
    HOLD           |gap 오차| < 2 cm, |theta| < 2°, |v| < 0.01 을 1.5 s 유지하면 PARKED
"""
import csv
import json
import math
import os
import time

import numpy as np
import rclpy
from dd_interfaces.srv import Park
from dd_mission.object_dock import ObjectDock
from dd_mission.teach_dock import TeachDock
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.task import Future
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def wrap90(a):
    """직선 방향은 180° 모호하다 -> (-90°, 90°] 로."""
    a = wrap(a)
    if a > math.pi / 2:
        a -= math.pi
    elif a <= -math.pi / 2:
        a += math.pi
    return a


def fit_line(pts, iters=2, inlier=0.03):
    """PCA 직선 피팅 + 이상점 제거. 반환: (점들의 평균, 방향 단위벡터, 사용한 점 수) 또는 None."""
    if len(pts) < 2:
        return None
    use = pts
    for _ in range(iters + 1):
        m = use.mean(axis=0)
        w, v = np.linalg.eigh(np.cov((use - m).T))
        d = v[:, np.argmax(w)]
        n = np.array([-d[1], d[0]])
        res = np.abs((pts - m) @ n)
        nxt = pts[res < inlier]
        if len(nxt) < 2 or len(nxt) == len(use):
            break
        use = nxt
    return m, d, len(use)


class ParkingController(Node):

    def __init__(self):
        super().__init__('parking_controller')
        P = self.declare_parameter
        P('track', 'expert')               # expert | beginner | object | teach
        P('dock_dir', '~/dd_docks')        # teach: record_table --dock 이 저장한 폴더
        P('work_time', 0.0)                # object, teach: undock 때 물러나기 전에 이만큼 서 있는다 [s] (로봇팔 작업 자리)
        P('target_gap', 0.15)              # 목표 간격 [m]
        P('half_width', 0.20)              # 로봇 중심 ~ 옆면(바퀴 바깥) [m]
        P('half_length', 0.27)             # 로봇 중심 ~ 앞면(범퍼) [m]
        P('roi_range', 1.0)                # ROI 최대 거리 [m]
        P('min_points', 8)
        P('k_theta', 0.8)                  # 각도 P 게인 [rad/s per rad]
        P('k_d', 0.3)                      # 거리 P 게인 [m/s per m]
        P('v_max', 0.06)
        P('w_max', 0.6)
        P('align_tol_deg', 1.0)            # 정렬 단계 종료 각도
        P('done_dist', 0.02)
        P('done_yaw_deg', 2.0)
        P('done_hold', 1.5)
        # 하드 스톱/회전 여유 계산용 실제 충돌 모양 (dd.urdf): 몸체 0.5x0.3 + 앞 라이다 -> 0.56x0.32,
        # 바퀴 (x ±0.08, y ±0.20). half_width/half_length 는 '간격' 정의용이라 따로 둔다.
        P('body_half_length', 0.28)        # 중심 ~ 앞 끝 (라이다 포함)
        P('body_rear_length', 0.25)        # 중심 ~ 뒤 끝
        P('body_half_width', 0.16)
        P('wheel_half_length', 0.08)
        P('hard_stop', 0.02)               # 몸체 ~ 장애물 최소 거리 [m]
        P('rotate_clearance', 0.03)        # 90° 회전 시 모서리 ~ 면 최소 여유 [m]
        P('undock_distance', 0.45)         # undock: 로봇 중심 ~ 정면 면 거리가 이만큼 될 때까지 후진 [m]
        # ROI: 정면은 x > roi_front_min, |y| < roi_front_half / 옆은 y > 0.05, |x| < roi_side_half
        P('roi_front_min', 0.1)
        P('roi_front_half', 0.35)
        P('roi_side_half', 0.45)
        P('undock_search', 0.6)            # undock 때 이 거리 안의 면만 테이블로 본다 [m]
        P('sensor_timeout', 0.0)           # /scan, /odom 이 이만큼 끊기면 정지, 실패 [s]. 0 = 끔 (실차는 켠다)
        P('max_time', 40.0)                # 주차기 자체 제한 시간 [s] (미션 노드의 parking_timeout 과 별개)
        P('maneuver_angle_deg', 15.0)      # SIDE_CORRECT 회전각 beta (크면 앞 모서리가 면에 너무 붙음)
        P('maneuver_min', 0.03)
        P('maneuver_max', 0.12)
        P('max_maneuvers', 8)
        # track:=object (설명은 object_dock.py)
        obj = {'pre_gap': 0.35, 'width_min': 0.06, 'width_max': 0.60, 'tol_dist': 0.010, 'tol_lat': 0.015,
               'tol_yaw_deg': 2.0, 'max_retries': 3}
        for k, v in obj.items():
            P('object_' + k, v)
        P('quiet_time', 0.6)               # /cmd_vel 이 이만큼 조용하면 시작 [s]
        P('quiet_timeout', 6.0)
        P('log_file', '~/.ros/dd_parking_log.csv')
        p = lambda n: self.get_parameter(n).value
        self.cfg = {n: p(n) for n in (
            'track', 'target_gap', 'half_width', 'half_length', 'roi_range', 'min_points', 'k_theta', 'k_d',
            'v_max', 'w_max', 'align_tol_deg', 'done_dist', 'done_yaw_deg', 'done_hold', 'hard_stop',
            'rotate_clearance', 'body_half_length', 'body_rear_length', 'body_half_width', 'wheel_half_length', 'max_time', 'undock_distance',
            'roi_front_min', 'roi_front_half', 'roi_side_half', 'undock_search', 'sensor_timeout',
            'maneuver_angle_deg', 'maneuver_min', 'maneuver_max', 'max_maneuvers',
            'quiet_time', 'quiet_timeout', 'dock_dir', 'work_time')}
        self.docking = self.cfg['track'] in ('object', 'teach')
        self.dock = (TeachDock if self.cfg['track'] == 'teach' else ObjectDock)(target_gap=self.cfg['target_gap'], half_length=self.cfg['half_length'],
                               v_max=self.cfg['v_max'], w_max=self.cfg['w_max'], **{k: p('object_' + k) for k in obj})
        self.dock_msg = ''
        self.dock_final = (float('nan'), float('nan'))
        self.log_file = os.path.expanduser(p('log_file'))

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.status_pub = self.create_publisher(String, 'park/status', 10)
        self.object_pub = self.create_publisher(PoseStamped, 'park/object', 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 20)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 20)
        # async 서비스 콜백은 끝날 때까지 자기 callback group 을 붙잡는다 -> 제어 타이머와 다른 그룹에 둔다
        srv_group = ReentrantCallbackGroup()
        self.create_service(Park, 'park/start', self.srv_start, callback_group=srv_group)
        self.create_service(Trigger, 'park/cancel', self.srv_cancel, callback_group=srv_group)
        self.create_service(Trigger, 'park/undock', self.srv_undock, callback_group=srv_group)
        self.tf = Buffer()
        TransformListener(self.tf, self)

        self.laser = None          # (x, y, yaw) of laser in base_footprint
        self.scan = None
        self.scan_rx = self.odom_rx = 0.0           # 마지막 수신 시각 (monotonic)
        self.odom = None           # (x, y, yaw, v, w)
        self.last_cmd_rx = None    # 다른 노드의 /cmd_vel 을 마지막으로 받은 시각 (대기 단계에서만 의미)
        self.phase = 'IDLE'
        self.active = False
        self.result_future = None
        self.meas = {}
        self.create_timer(0.05, self.control)       # 20 Hz
        self.create_timer(0.1, self.publish_status)
        self.get_logger().info(f'정밀 주차기 준비 (track={self.cfg["track"]}, 목표 간격 {self.cfg["target_gap"]:.2f} m)')

    # ================================================================ 입력
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_scan(self, msg):
        self.scan = msg
        self.scan_rx = time.monotonic()
        if self.laser is None:
            try:
                t = self.tf.lookup_transform('base_footprint', msg.header.frame_id, Time())
                q = t.transform.rotation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                self.laser = (t.transform.translation.x, t.transform.translation.y, yaw)
                self.get_logger().info(f'라이다 위치 (base_footprint 기준): x={self.laser[0]:.3f} y={self.laser[1]:.3f}')
            except Exception:  # noqa: BLE001
                pass
        # teach 는 계산이 무거워 맞추는 동안만 돌린다
        if self.laser is not None and (self.cfg['track'] == 'object' or
                                       (self.cfg['track'] == 'teach' and self.active and self.phase == 'OBJECT')):
            f = self.dock.add_scan(Time.from_msg(msg.header.stamp).nanoseconds * 1e-9,
                                   self.points(5.0 if self.cfg['track'] == 'teach' else None))
            if f is not None and self.cfg['track'] == 'object':
                o = PoseStamped()
                o.header.stamp, o.header.frame_id = msg.header.stamp, 'base_footprint'
                o.pose.position.x, o.pose.position.y = f[0], f[1]
                o.pose.orientation.z, o.pose.orientation.w = math.sin(f[2] / 2), math.cos(f[2] / 2)
                self.object_pub.publish(o)

    def on_odom(self, msg):
        self.odom_rx = time.monotonic()
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.odom = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw,
                     msg.twist.twist.linear.x, msg.twist.twist.angular.z)
        self.odom_t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        self.dock.add_odom(self.odom_t, *self.odom[:3])

    def on_cmd(self, msg):
        if not self.publishing:
            self.last_cmd_rx = self.now()

    @property
    def publishing(self):
        return self.active and self.phase not in ('WAIT_QUIET',)

    # ================================================================ 측정 (ROI -> 직선 피팅 -> 오차)
    def points(self, limit=None):
        """스캔 -> base_footprint 좌표 점들 (limit [m] 이내, 기본은 roi_range + 0.6)."""
        s, L = self.scan, self.laser
        if s is None or L is None:
            return None
        r = np.asarray(s.ranges, dtype=float)
        a = s.angle_min + np.arange(len(r)) * s.angle_increment + L[2]
        ok = np.isfinite(r) & (r > s.range_min) & (r < (limit or self.cfg['roi_range'] + 0.6))
        r, a = r[ok], a[ok]
        return np.stack([L[0] + r * np.cos(a), L[1] + r * np.sin(a)], axis=1)

    def measure(self):
        """현재 스캔으로 정면/왼쪽 면을 피팅한다. 결과는 self.meas 에 넣는다."""
        pts = self.points()
        m = {'ok': pts is not None}
        if pts is None:
            self.meas = m
            return m
        hl, hw, rng = self.cfg['half_length'], self.cfg['half_width'], self.cfg['roi_range']
        # 몸체 ~ 점 최소 거리 (하드 스톱). 몸체 사각형과 바퀴 사각형 중 가까운 쪽
        def box_dist(front, rear, ay):
            dx = np.maximum(np.maximum(pts[:, 0] - front, -rear - pts[:, 0]), 0.0)
            return np.hypot(dx, np.maximum(np.abs(pts[:, 1]) - ay, 0.0))
        bhl, wl = self.cfg['body_half_length'], self.cfg['wheel_half_length']
        near = np.minimum(box_dist(bhl, self.cfg['body_rear_length'], self.cfg['body_half_width']),
                          box_dist(wl, wl, hw))
        m['clearance'] = float(near.min()) if len(near) else float('inf')
        m['clear_front'] = bool(len(near) and pts[np.argmin(near), 0] > bhl - 0.02)

        def face(roi, kind):
            sel = pts[roi]
            if len(sel) < self.cfg['min_points']:
                return None
            f = fit_line(sel)
            if f is None or f[2] < self.cfg['min_points']:
                return None
            mean, d, n_used = f
            phi = wrap90(math.atan2(d[1], d[0]))
            normal = np.array([-d[1], d[0]])
            dist = float(abs(mean @ normal))                    # 로봇 중심 ~ 면 (수직 거리)
            if kind == 'front':
                theta = wrap90(phi - math.pi / 2)               # 면이 로봇 y 축과 평행해야 0
                gap = dist - hl
            else:
                theta = phi                                     # 면이 로봇 x 축과 평행해야 0
                gap = dist - hw
            return {'dist': dist, 'gap': gap, 'theta': theta, 'n': n_used, 'center_x': float(mean[0])}

        m['front'] = face((pts[:, 0] > self.cfg['roi_front_min']) & (pts[:, 0] < rng + hl)
                          & (np.abs(pts[:, 1]) < self.cfg['roi_front_half']), 'front')
        m['side'] = face((pts[:, 1] > 0.05) & (pts[:, 1] < rng + hw)
                         & (np.abs(pts[:, 0]) < self.cfg['roi_side_half']), 'side')
        self.meas = m
        return m

    # ================================================================ 서비스
    def begin(self, mode, table, first_phase):
        self.mode = mode                   # park | undock
        self.table = table
        self.t_start = self.now()
        self.maneuvers = 0
        self.hold_start = None
        self.hard_since = None
        self.hard_events = 0
        self.last_cmd_rx = None
        self.result = None
        self.active = True
        self.set_phase(first_phase)
        self.result_future = Future()
        return self.result_future

    async def srv_start(self, req, res):
        if self.active:
            res.success, res.message = False, '이미 동작 중'
            return res
        if self.cfg['track'] == 'teach':
            path = os.path.join(os.path.expanduser(self.cfg['dock_dir']), f'dock_{req.table_id}.npz')
            try:
                self.dock.load(np.load(path)['points'])
            except (OSError, KeyError, ValueError):
                res.success = False
                res.message = f'가르친 자리가 없습니다: {path} (record_table {req.table_id} --dock 으로 저장)'
                self.get_logger().warn(res.message)
                return res
        self.get_logger().info(f'===== Table {req.table_id} 정밀 주차 시작 (track={self.cfg["track"]}) =====')
        await self.begin('park', req.table_id, 'WAIT_QUIET')    # control() 이 끝나면 채운다
        ok, msg = self.result
        gap, th = self.final_errors()
        res.success, res.message = ok, msg
        res.final_distance, res.final_theta_deg = float(gap), float(th)
        res.elapsed_sec = float(self.now() - self.t_start)
        return res

    async def srv_undock(self, req, res):
        """주차 자리에서 빠져나오기: 옆에 테이블이 있으면 왼쪽 90° 회전(테이블을 정면으로) -> 후진.
        Nav2 는 테이블에 15 cm 붙은 자리에서 출발 경로를 못 만든다 (footprint 가 inflation 안쪽)."""
        if self.active:
            res.success, res.message = False, '이미 동작 중'
            return res
        self.get_logger().info('===== 주차 자리 빠져나오기 (undock) =====')
        await self.begin('undock', getattr(self, 'table', 0),
                         'UNDOCK_OBJECT' if self.docking else 'UNDOCK_CHECK')
        res.success, res.message = self.result
        return res

    def srv_cancel(self, req, res):
        if self.active:
            self.finish(False, '취소됨 (/park/cancel)')
            res.message = '주차 취소, 정지'
        else:
            self.cmd_pub.publish(Twist())
            res.message = '주차 중 아님'
        res.success = True
        return res

    # ================================================================ 제어 루프 (20 Hz)
    def set_phase(self, ph):
        if ph != self.phase:
            self.get_logger().info(f'  [주차] {self.phase} -> {ph}')
        self.phase = ph
        self.phase_t = self.now()

    def send(self, v, w):
        c = Twist()
        c.linear.x = float(clamp(v, -self.cfg['v_max'], self.cfg['v_max']))
        c.angular.z = float(clamp(w, -self.cfg['w_max'], self.cfg['w_max']))
        self.cmd_pub.publish(c)

    def control(self):
        if not self.active:
            return
        m = self.measure()
        now = self.now()
        cfg = self.cfg
        if self.phase == 'WAIT_QUIET':
            # Nav2 가 /cmd_vel 을 다 멈췄는지 확인 (가이드 5.7 '동시 발행 충돌 방지')
            quiet_for = now - (self.last_cmd_rx if self.last_cmd_rx is not None else self.phase_t)
            if quiet_for >= cfg['quiet_time'] and self.odom and self.laser:
                if self.docking:
                    self.dock.reset()
                    self.dock_msg = ''
                self.set_phase({'beginner': 'BEGINNER', 'object': 'OBJECT', 'teach': 'OBJECT'}.get(cfg['track'], 'FRONT_ALIGN'))
            elif now - self.phase_t > cfg['quiet_timeout']:
                self.finish(False, '/cmd_vel 이 조용해지지 않음 (다른 노드가 계속 발행 중)')
            return
        if not m.get('ok') or self.odom is None:
            self.send(0, 0)
            return

        # 실차: 라이다나 HAT 이 끊기면 옛 값으로 계속 움직이지 않게 멈춘다
        silent = time.monotonic() - min(self.scan_rx, self.odom_rx)
        if 0.0 < cfg['sensor_timeout'] < silent:
            return self.finish(False, f'센서 끊김: /scan 또는 /odom 이 {silent:.1f} s 동안 없음')

        if now - self.t_start > cfg['max_time']:
            return self.finish(False, f'주차기 제한 시간 {cfg["max_time"]:.0f} s 초과')

        # ---- 하드 스톱: 몸체 ~ 장애물이 hard_stop 보다 가까우면 ----
        # 계획된 제자리 회전(TURN, UNDOCK_TURN)은 모서리 여유를 미리 계산했으므로 1 cm 까지 허용
        limit = min(cfg['hard_stop'], 0.01) if self.phase in ('TURN', 'UNDOCK_TURN') else cfg['hard_stop']
        if m['clearance'] < limit:
            if self.phase in ('MV_BACK', 'HOLD') and m['clearance'] > 0.01:
                pass                             # 원래 방향으로 되돌리는 회전 / 정지 유지는 계속 (멀어지는 동작)
            elif self.phase == 'MV_DRIVE':
                # 보정 이동 중 모서리가 붙음 -> 이번 보정은 여기서 끝내고 원래 방향으로 되돌린다
                self.hard_events += 1
                self.get_logger().warn(f'  [주차] 하드 스톱 ({m["clearance"] * 100:.1f} cm): 보정 이동 중단')
                self.send(0, 0)
                self.set_phase('MV_BACK')
                return
            else:
                if self.hard_since is None:
                    self.hard_since = now
                    self.hard_events += 1
                    self.get_logger().warn(f'  [주차] 하드 스톱 ({m["clearance"] * 100:.1f} cm) in {self.phase}')
                self.send(-0.02 if m['clear_front'] else 0.0, 0.0)   # 앞에 있으면 살짝 물러남 (가이드)
                if now - self.hard_since > 2.0:
                    self.finish(False, f'하드 스톱: 장애물까지 {m["clearance"] * 100:.1f} cm')
                return
        self.hard_since = None
        if self.hard_events > 3:
            return self.finish(False, f'하드 스톱 {self.hard_events}회 (장애물에 너무 붙음)')

        getattr(self, 'ph_' + self.phase.lower())(m, now)

    # ---------------------------------------------------------------- 초급 트랙
    def ph_beginner(self, m, now):
        f = m['front']
        if f is None:
            return self.finish(False, '정면에 테이블 면이 안 보임')
        e = f['gap'] - self.cfg['target_gap']
        if e > 0.03:
            self.send(min(0.05, max(0.01, 0.3 * e)), 0.0)
        elif e < -0.03:
            self.send(-0.02, 0.0)
        else:
            self.send(0.0, 0.0)
            self.finish(True, 'PARKED (초급: 정면 근접 정지)')

    # ---------------------------------------------------------------- 물체 앞 정위치
    def ph_object(self, m, now):
        v, w, done = self.dock.step(self.odom_t, self.odom[3], self.odom[4])
        if self.dock.message != self.dock_msg and done is None:
            self.dock_msg = self.dock.message
            self.get_logger().info(f'  [정위치] {self.dock_msg}')
        if done is None:
            return self.send(v, w)
        e = self.dock.errors()
        self.dock_final = (e[0] + self.cfg['target_gap'], math.degrees(e[2])) if e else (float('nan'), float('nan'))
        self.finish(done, ('정위치, ' if done else '') + self.dock.message)
        self.dock.reset()

    def ph_undock_object(self, m, now):
        """물체를 보며 준비 위치만큼 똑바로 물러난다. 뒤가 막히면 하드 스톱이 멈춘다."""
        if now - self.phase_t < max(0.1, self.cfg['work_time']):
            self.undock_start = self.odom[:2]
            return self.send(0, 0)
        moved = math.hypot(self.odom[0] - self.undock_start[0], self.odom[1] - self.undock_start[1])
        if moved >= self.dock.c['pre_gap'] - self.cfg['target_gap']:
            self.send(0, 0)
            if abs(self.odom[3]) < 0.01:
                self.finish(True, f'물러남 (후진 {moved * 100:.0f} cm)')
            return
        self.send(-self.cfg['v_max'], 0.0)

    # ---------------------------------------------------------------- 숙련자 트랙
    def ph_front_align(self, m, now):
        f = m['front']
        if f is None:
            return self.finish(False, '정면에 테이블 면이 안 보임 (standby 위치 확인)')
        if self.align(f['theta']):
            self.set_phase('FRONT_APPROACH')

    def ph_front_approach(self, m, now):
        f = m['front']
        if f is None:
            return self.finish(False, '접근 중 정면 면을 잃음')
        # 회전 뒤 옆 간격이 바로 목표가 되도록, 로봇 중심 ~ 면 = half_width + target_gap 까지 간다.
        # 단 제자리 회전 때 모서리(반경 r)가 면에 닿지 않아야 한다.
        r = math.hypot(self.cfg['body_half_length'], self.cfg['body_half_width'])
        self.rot_dist = max(self.cfg['half_width'] + self.cfg['target_gap'], r + self.cfg['rotate_clearance'])
        e = f['dist'] - self.rot_dist
        if abs(e) < 0.004:
            self.send(0, 0)
            self.turn_target = wrap(self.odom[2] - math.pi / 2)      # 오른쪽 90° -> 테이블이 왼쪽
            self.set_phase('TURN')
        else:
            v = clamp(self.cfg['k_d'] * 2 * e, -0.04, self.cfg['v_max'])
            if abs(v) < 0.006:
                v = math.copysign(0.006, e)
            self.send(v, self.cfg['k_theta'] * f['theta'])

    def ph_turn(self, m, now):
        if self.turn_to(self.turn_target):
            self.set_phase('SIDE_ALIGN')

    def ph_side_align(self, m, now):
        s = m['side']
        if s is None:
            return self.finish(False, '왼쪽 옆에 테이블 면이 안 보임')
        if not self.align(s['theta']):
            return
        e = s['gap'] - self.cfg['target_gap']
        if abs(e) <= self.cfg['done_dist'] * 0.5:
            self.hold_start = None
            self.set_phase('HOLD')
            return
        if self.maneuvers >= self.cfg['max_maneuvers']:
            return self.finish(False, f'거리 보정 {self.maneuvers}회 안에 못 맞춤 (오차 {e * 100:.1f} cm)')
        # 가이드 2단계: 테이블 쪽(또는 반대쪽)으로 beta 회전 -> s 이동 -> 원래 방향으로
        self.maneuvers += 1
        beta = math.radians(self.cfg['maneuver_angle_deg'])
        direction = 1.0 if s['center_x'] >= 0 else -1.0             # 면 가운데 쪽으로 이동
        side = 1.0 if e > 0 else -1.0                                # +: 테이블 쪽(왼쪽)으로
        self.mv_yaw0 = self.odom[2]
        self.mv_turn = wrap(self.mv_yaw0 + side * direction * beta)
        self.mv_dist = clamp(abs(e) / math.sin(beta), self.cfg['maneuver_min'], self.cfg['maneuver_max'])
        self.mv_dir = direction
        self.get_logger().info(
            f'  [주차] 간격 오차 {e * 100:+.1f} cm -> 보정 {self.maneuvers}: '
            f'{math.degrees(side * direction * beta):+.0f}° 회전, {"전진" if direction > 0 else "후진"} '
            f'{self.mv_dist * 100:.1f} cm, 다시 정렬')
        self.set_phase('MV_TURN')

    def ph_mv_turn(self, m, now):
        if self.turn_to(self.mv_turn):
            self.mv_start = self.odom[:2]
            self.set_phase('MV_DRIVE')

    def ph_mv_drive(self, m, now):
        done = math.hypot(self.odom[0] - self.mv_start[0], self.odom[1] - self.mv_start[1])
        rem = self.mv_dist - done
        if rem <= 0.003:
            self.send(0, 0)
            self.set_phase('MV_BACK')
        else:
            self.send(self.mv_dir * clamp(0.8 * rem, 0.015, self.cfg['v_max']), 0.0)

    def ph_mv_back(self, m, now):
        if self.turn_to(self.mv_yaw0):
            self.set_phase('SIDE_ALIGN')

    def ph_hold(self, m, now):
        s = m['side']
        self.send(0, 0)
        if s is None:
            return self.set_phase('SIDE_ALIGN')
        e = s['gap'] - self.cfg['target_gap']
        good = (abs(e) < self.cfg['done_dist'] and abs(math.degrees(s['theta'])) < self.cfg['done_yaw_deg']
                and abs(self.odom[3]) < 0.01)
        if not good:
            self.hold_start = None
            if now - self.phase_t > 0.5:          # 0.5 s 넘게 벗어나면 다시 정렬
                self.set_phase('SIDE_ALIGN')
            return
        self.hold_start = self.hold_start or now
        if now - self.hold_start >= self.cfg['done_hold']:
            self.finish(True, f'PARKED (평행 주차, 보정 {self.maneuvers}회)')

    # ---------------------------------------------------------------- undock
    def ph_undock_check(self, m, now):
        """가까운 테이블 면이 정면인지 왼쪽 옆인지 고른다. 각도가 60° 넘게 틀어진 피팅은 다른 면의 점이
        ROI 에 섞인 것이라 버린다 (예: 정면을 볼 때 정면 면의 왼쪽 끝 점들이 '옆' ROI 에도 들어간다).
        주차 도중(예: 90° 회전 중간)에 취소돼도 가까운 면에 다시 맞춘 뒤 빠져나온다."""
        lim = math.radians(60)
        cands = [(k, f) for k, f in (('front', m['front']), ('side', m['side']))
                 if f is not None and f['dist'] < self.cfg['undock_search'] and abs(f['theta']) < lim]
        if not cands:
            return self.finish(True, f'주변 {self.cfg["undock_search"]:.1f} m 안에 테이블 면 없음 (그대로)')
        self.undock_face = min(cands, key=lambda c: c[1]['dist'])[0]
        self.set_phase('UNDOCK_ALIGN')

    def ph_undock_align(self, m, now):
        f = m[self.undock_face]
        if f is None:
            return self.finish(False, f'undock 중 {self.undock_face} 면을 잃음')
        if not self.align(f['theta']):
            return
        self.undock_start = self.odom[:2]
        if self.undock_face == 'front':
            self.set_phase('UNDOCK_BACK')
        else:
            # 평행 주차 상태: 오른쪽 90° 회전 -> 테이블을 등지고 전진. (왼쪽으로 돌면 라이다가 달린 앞 모서리
            # (반경 0.32 m)가 면 쪽으로 휜다. 오른쪽이면 뒤 모서리(반경 0.30 m)라 여유가 더 크고, 앞은 빈 공간)
            self.turn_target = wrap(self.odom[2] - math.pi / 2)
            self.undock_fwd = max(0.0, self.cfg['undock_distance'] - f['dist'])
            self.set_phase('UNDOCK_TURN')

    def ph_undock_turn(self, m, now):
        if self.turn_to(self.turn_target):
            self.undock_start = self.odom[:2]
            self.set_phase('UNDOCK_FWD')

    def ph_undock_fwd(self, m, now):
        moved = math.hypot(self.odom[0] - self.undock_start[0], self.odom[1] - self.undock_start[1])
        if moved >= self.undock_fwd:
            self.send(0, 0)
            if abs(self.odom[3]) < 0.01:
                self.finish(True, f'빠져나옴 (오른쪽 90° 회전 후 전진 {moved * 100:.0f} cm)')
            return
        self.send(min(self.cfg['v_max'], 0.02 + self.undock_fwd - moved), 0.0)

    def ph_undock_back(self, m, now):
        f = m['front']
        moved = math.hypot(self.odom[0] - self.undock_start[0], self.odom[1] - self.undock_start[1])
        far = f is not None and f['dist'] >= self.cfg['undock_distance']
        if far or moved > 0.5:
            self.send(0, 0)
            if abs(self.odom[3]) < 0.01:
                self.finish(True, f'빠져나옴 (후진 {moved * 100:.0f} cm)')
            return
        self.send(-0.06, self.cfg['k_theta'] * f['theta'] if f else 0.0)

    # ---------------------------------------------------------------- 공통 동작
    def align(self, theta):
        """LiDAR 각도 오차로 제자리 회전. 맞으면 True."""
        tol = math.radians(self.cfg['align_tol_deg'])
        if abs(theta) < tol:
            self.send(0, 0)
            return abs(self.odom[4]) < 0.05
        w = self.cfg['k_theta'] * theta
        w = math.copysign(max(abs(w), 0.05), w)
        self.send(0.0, w)
        return False

    def turn_to(self, target):
        """엔코더(odom) yaw 로 제자리 회전. 도착하면 True."""
        e = wrap(target - self.odom[2])
        if abs(e) < math.radians(1.0):
            self.send(0, 0)
            return abs(self.odom[4]) < 0.05
        w = clamp(1.5 * e, -self.cfg['w_max'], self.cfg['w_max'])
        self.send(0.0, math.copysign(max(abs(w), 0.08), w))
        return False

    def final_errors(self):
        if self.docking:
            return self.dock_final
        m = self.meas or {}
        f = m.get('front') if self.cfg['track'] == 'beginner' else m.get('side')
        if not f:
            return float('nan'), float('nan')
        return f['gap'], math.degrees(f['theta'])

    def finish(self, ok, msg):
        self.cmd_pub.publish(Twist())          # 반드시 0 을 보내고
        self.active = False                    # 발행 중단
        gap, th = self.final_errors()
        el = self.now() - self.t_start
        self.set_phase('DONE' if ok else 'FAILED')
        if self.mode == 'undock':
            text = f'===== undock {"완료" if ok else "실패"}: {msg} ({el:.1f} s) ====='
        else:
            text = (f'===== Table {self.table} 주차 {"완료" if ok else "실패"}: {msg}  '
                    f'간격 {gap:.3f} m (목표 {self.cfg["target_gap"]:.2f}), 각도 {th:+.2f}°, {el:.1f} s =====')
            self.write_log(ok, gap, th, el, msg)
        # rclpy 로거는 한 호출 위치에서 심각도를 바꿀 수 없다 -> 호출을 나눈다
        if ok:
            self.get_logger().info(text)
        else:
            self.get_logger().warn(text)
        self.result = (ok, msg)
        if self.result_future is not None and not self.result_future.done():
            self.result_future.set_result(True)

    def write_log(self, ok, gap, th, el, msg):
        """가이드 '정량 검증': 결과를 CSV 로 남긴다 (나중에 히스토그램/합격률 계산)."""
        try:
            new = not os.path.exists(self.log_file)
            os.makedirs(os.path.dirname(self.log_file), exist_ok=True)
            with open(self.log_file, 'a', newline='') as f:
                w = csv.writer(f)
                if new:
                    w.writerow(['wall_time', 'table', 'track', 'success', 'gap_m', 'theta_deg', 'elapsed_s', 'message'])
                w.writerow([time.strftime('%Y-%m-%d %H:%M:%S'), self.table, self.cfg['track'], int(ok),
                            f'{gap:.4f}', f'{th:.3f}', f'{el:.2f}', msg])
        except OSError as e:
            self.get_logger().warn(f'로그 파일 기록 실패: {e}')

    def publish_status(self):
        m = self.meas or {}
        f = m.get('front') if (self.cfg['track'] == 'beginner' or self.phase.startswith('FRONT')) else m.get('side')
        st = {'active': self.active, 'phase': self.phase, 'track': self.cfg['track'],
              'gap': round(f['gap'], 3) if f else None,
              'theta': round(math.degrees(f['theta']), 2) if f else None,
              'target_gap': self.cfg['target_gap'],
              'step': self.dock.state if self.phase == 'OBJECT' else None,
              'clearance': round(m['clearance'], 3) if m.get('clearance') is not None else None}
        self.status_pub.publish(String(data=json.dumps(st)))


def main(args=None):
    import signal
    # 백그라운드(&)로 띄우면 SIGINT 가 '무시'로 상속된다 -> Ctrl-C/launch 종료가 안 먹으므로 되돌린다
    signal.signal(signal.SIGINT, signal.default_int_handler)
    rclpy.init(args=args)
    node = ParkingController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
