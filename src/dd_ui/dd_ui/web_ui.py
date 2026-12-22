"""브라우저로 실차를 조작하는 웹 화면 (Pi 에서 실행, 추가 설치 없음).

    bash ~/DD_SLAM/src/dd_ui/install_service.sh   # 권장: Pi 를 켜면 저절로 켜지고, 터미널을 닫아도 꺼지지 않는다
    ros2 run dd_ui web_ui                          # 이 터미널에서만 (터미널이 닫히면 로봇까지 끄고 끝난다)

안전
    - 조종은 누르고 있는 동안만. 화면에서 신호가 DEADMAN 초 끊기면 정지 명령을 보낸다.
      (그 뒤에도 base_driver 와 ESP32 가 각각 0.5 초 끊김에 정지한다)
    - PIN (~/.ros/dd_ui_pin) 을 아는 사람만 조작한다. 암호화는 없으므로 믿는 Wi-Fi 에서만 쓴다.
    - 정지 버튼은 소프트웨어 정지다. 확실한 비상 정지는 12 V 전원.
"""
import argparse
import hmac
import io
import json
import math
import os
import secrets
import signal
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
import rclpy
from action_msgs.msg import GoalStatusArray
from action_msgs.srv import CancelGoal
from ament_index_python.packages import get_package_share_directory
from dd_navigation import zones
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid, Path
from PIL import Image
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState, Imu, LaserScan
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

from dd_ui import locate, maps
from dd_ui.robot_process import LOG, MODES, RobotProcess, UiError, list_maps, map_folder

DEADMAN = 0.4                       # s, 화면에서 조종 신호가 이만큼 끊기면 정지
FRESH = 2.0                         # s, 이보다 오래된 센서 값은 '끊김'
SPEEDS = {'slow': (0.05, 0.4), 'normal': (0.08, 0.6), 'fast': (0.136, 1.02)}   # 뒤 둘은 wasd_teleop 의 보통 / Shift
EVENTS = os.path.expanduser('~/.ros/dd_ui_events.log')    # 무엇이 언제 왜 켜지고 꺼졌는지
PIN_FILE = os.path.expanduser('~/.ros/dd_ui_pin')
# Nav2 (Jazzy) 오류 번호 -> 사람이 읽을 말
NAV_ERRORS = {
    0: '자율주행 내부 응답이 늦었습니다 (장애물 때문이 아님). 다시 눌러 보세요',
    105: '장애물에 막혀 더 나아가지 못했습니다', 106: '앞이 막혀 갈 수 없습니다',
    203: '차의 현재 위치가 지도 밖입니다', 204: '목표가 지도 밖입니다', 205: '출발 위치가 장애물 / 금지 구역 위입니다. 위치를 맞추거나 차를 옮기세요',
    206: '목표가 장애물 / 금지 구역 위입니다', 207: '경로 계산 시간이 초과됐습니다', 208: '갈 수 있는 길이 없습니다',
}

PLACE_TEXT = {
    '': '위치를 아직 확인하지 못했습니다. 잠시 뒤 다시 누르세요',
    'checking': '라이다로 위치를 확인하는 중입니다. 잠시 뒤 다시 누르세요',
    'bad': '차가 화면과 다른 곳에 있는 것 같습니다. [내 위치 찾기]로 위치를 맞추세요',
    'unsure': '위치가 맞는지 확인하지 못했습니다. [내 위치 찾기]로 맞추거나, 빨간 점이 벽과 겹치면 [지금 위치가 맞음]을 누르세요',
}


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def event(text):
    try:
        if os.path.exists(EVENTS) and os.path.getsize(EVENTS) > 200000:
            os.replace(EVENTS, EVENTS + '.old')
        with open(EVENTS, 'a', encoding='utf-8') as f:
            f.write(time.strftime('%m-%d %H:%M:%S ') + text + '\n')
    except OSError:
        pass


def number(v, lo, hi, name):
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or not lo <= v <= hi:
        raise UiError(f'{name} 값이 잘못됐습니다')
    return float(v)


def grid_png(a):
    """칸 값 (-1 모름, 0 빈 곳 ~ 100 벽), 0 행이 아래 -> PNG."""
    a = np.asarray(a, dtype=np.int16)
    g = np.where(a < 0, 205, 254 - np.clip(a, 0, 100) * 254 // 100).astype(np.uint8)
    buf = io.BytesIO()
    Image.fromarray(g[::-1]).save(buf, 'PNG', compress_level=1)
    return buf.getvalue()


def blocked(a, res, ox, oy, x, y, radius=0.1):
    """(x, y) 둘레 radius 안에 벽 / 금지 칸 (65 이상) 이 있는지. a 는 0 행이 아래."""
    r = int(math.ceil(radius / res))
    row, col = int((y - oy) / res), int((x - ox) / res)
    if not (0 <= row < a.shape[0] and 0 <= col < a.shape[1]):
        return False                            # 지도 밖은 Nav2 가 판단한다
    return bool((a[max(0, row - r):row + r + 1, max(0, col - r):col + r + 1] >= 65).any())


class Drive:
    """조종 신호 하나를 관리한다. 오래된 순번은 버리고, 먼저 잡은 화면이 놓을 때까지 다른 화면은 못 끼어든다."""

    def __init__(self):
        self.lock = threading.Lock()
        self.owner, self.seq, self.t = None, {}, 0.0
        self.cmd = (0.0, 0.0)
        self.block_until = 0.0

    def set(self, client, seq, v, w, now):
        """받아들였으면 True. 새로 조종을 시작한 것이면 'start'."""
        with self.lock:
            if seq <= self.seq.get(client, -1):
                return False
            if len(self.seq) > 50:
                self.seq.clear()
            self.seq[client] = seq
            if now < self.block_until:
                return False
            active = self.owner is not None and now - self.t < DEADMAN
            if active and self.owner != client:
                raise UiError('다른 화면에서 조종 중입니다')
            if v == 0 and w == 0:
                if self.owner == client:
                    self.cmd, self.t = (0.0, 0.0), -1e9
                return True
            self.owner, self.cmd, self.t = client, (v, w), now
            return True if active else 'start'

    def stop(self, now, hold=1.0):
        """정지: hold 초 동안 새 조종도 받지 않는다."""
        with self.lock:
            self.cmd, self.t, self.block_until = (0.0, 0.0), -1e9, now + hold
            self.owner = self.owner or 'stop'

    def output(self, now):
        """지금 보낼 (v, w). 보낼 것이 없으면 None."""
        with self.lock:
            if now < self.block_until:
                return (0.0, 0.0)
            if self.owner is None:
                return None
            if now - self.t < DEADMAN:
                return self.cmd
            self.owner = None                   # 뗐거나 끊김: 0 을 한 번 보내고 조용해진다
            return (0.0, 0.0)


class MoveWatch:
    """바퀴는 멈춰 있는데 IMU 가 계속 흔들리면 사람이 차를 든 것으로 본다. 0.1 초마다 feed 를 부른다."""

    GYRO, ACCEL = 0.25, 1.5             # rad/s, m/s^2. 가만히 있을 때와의 차이
    HITS, WINDOW = 4, 6                 # 최근 WINDOW 번 중 HITS 번 이상 (툭 건드린 것은 무시)

    def __init__(self):
        self.odom, self.still_since, self.rest, self.hits = None, 0.0, [], []

    def feed(self, now, odom, imu):
        imu = np.asarray(imu, dtype=float)      # 각속도 3 + 가속도 3
        o = self.odom
        if o is None or math.hypot(odom[0] - o[0], odom[1] - o[1]) > 0.002 or abs(odom[2] - o[2]) > 0.005:
            self.odom, self.still_since, self.hits = odom, now, []
            return False
        if now - self.still_since < 0.7:        # 막 멈춘 직후의 출렁임
            return False
        if len(self.rest) < 10:                 # 처음 1 초로 가만히 있을 때의 값을 잡는다
            self.rest.append(imu)
            return False
        base = np.median(self.rest, axis=0)
        d = imu - base
        hit = np.linalg.norm(d[:3]) > self.GYRO or np.linalg.norm(d[3:]) > self.ACCEL
        if not hit:
            self.rest = self.rest[-49:] + [imu]
        self.hits = self.hits[-(self.WINDOW - 1):] + [bool(hit)]
        return sum(self.hits) >= self.HITS


class UiNode(Node):

    def __init__(self, robot):
        super().__init__('dd_web_ui')
        self.robot = robot
        self.drive = Drive()
        self.tf = {}                            # child -> (parent, (x, y, yaw), 받은 시각)
        self.scan = self.battery = self.map_msg = None
        self.scan_t = self.battery_t = 0.0
        self.map_version = 0
        self.map_png = (None, None)
        self.path, self.nav_active = [], False
        self.nav_text = ''
        self.goal_handle = None
        self.died_pid = None
        self.nav_ready = False
        self.imu, self.watch, self.moved = None, MoveWatch(), False
        self.place = ''                         # 켠 뒤 위치 확인: '' 아직 / checking / ok / bad / unsure
        self.on_ready = None                    # 자율주행이 준비되면 부를 위치 확인 (App.verify)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        many = QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.create_subscription(TFMessage, '/tf_static', self.on_tf, many)
        # 자주 오는 것은 올 때마다 깨어나지 않고 0.1 초마다 모아서 꺼낸다 (Pi 부하). 그래서 executor 에 넣지 않는 노드에 둔다
        self.inbox = rclpy.create_node('dd_web_ui_inbox')
        self.polled = [(self.inbox.create_subscription(t, topic, cb, qos), cb) for t, topic, cb, qos in (
            (TFMessage, '/tf', self.on_tf, 40),
            (Imu, '/imu/data', self.on_imu, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)),
            (LaserScan, '/scan', self.on_scan, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)),
            (BatteryState, '/battery', self.on_battery, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)))]
        self.create_timer(0.1, self.poll_inbox)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(Path, '/plan', self.on_path, 1)
        self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', self.on_status, latched)
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.cancel_cli = self.create_client(CancelGoal, '/navigate_to_pose/_action/cancel_goal')
        self.state_cli = self.create_client(GetState, '/bt_navigator/get_state')
        self.clear_cli = [self.create_client(ClearEntireCostmap, f'/{c}_costmap/clear_entirely_{c}_costmap')
                          for c in ('global', 'local')]
        self.trigger = [self.create_client(Trigger, s) for s in ('/mission/cancel', '/park/cancel')]
        self.create_timer(0.05, self.send_drive)
        self.create_timer(2.0, self.check_nav)

    # ---------------------------------------------------------------- 받기
    def poll_inbox(self):
        for sub, cb in self.polled:
            for _ in range(40):
                with sub.handle:
                    got = sub.handle.take_message(sub.msg_type, False)
                if got is None:
                    break
                cb(got[0])
        odom, imu, self.imu = self.odom_pose(), self.imu, None
        if odom and imu and 'odom' in self.tf and self.watch.feed(time.monotonic(), odom, imu) and not self.moved:
            self.moved = True
            event('차가 옮겨진 것 같음 (바퀴는 멈췄는데 IMU 가 흔들림)')
            if self.nav_active:
                self.stop()

    def on_imu(self, m):
        g, a = m.angular_velocity, m.linear_acceleration
        self.imu = (g.x, g.y, g.z, a.x, a.y, a.z)

    def odom_pose(self):
        """바퀴로 잰 위치. 끊겼으면 None."""
        t = self.tf.get('base_footprint')
        return t[1] if t and t[0] == 'odom' and time.monotonic() - t[2] < FRESH else None

    def scan_in(self, frame, limit):
        """라이다 점을 frame 좌표로 (N, 2). 없으면 None."""
        scan = self.scan
        laser = self.lookup(frame, scan.header.frame_id) if scan is not None and time.monotonic() - self.scan_t < FRESH else None
        if laser is None:
            return None
        r = np.asarray(scan.ranges, dtype=float)
        i = np.arange(0, len(r), max(1, len(r) // limit))
        r = r[i]
        ok = np.isfinite(r) & (r >= scan.range_min) & (r <= scan.range_max)
        a = laser[2] + scan.angle_min + i[ok] * scan.angle_increment
        return np.stack([laser[0] + r[ok] * np.cos(a), laser[1] + r[ok] * np.sin(a)], 1)

    def on_tf(self, msg):
        now = time.monotonic()
        for t in msg.transforms:
            v = t.transform.translation
            self.tf[t.child_frame_id] = (t.header.frame_id, (v.x, v.y, yaw_of(t.transform.rotation)), now)

    def on_scan(self, msg):
        self.scan, self.scan_t = msg, time.monotonic()

    def on_battery(self, msg):
        self.battery, self.battery_t = msg.voltage, time.monotonic()

    def on_map(self, msg):
        self.map_msg = msg
        self.map_version += 1

    def on_path(self, msg):
        p = msg.poses
        step = max(1, len(p) // 100)
        self.path = [[round(q.pose.position.x, 3), round(q.pose.position.y, 3)] for q in p[::step] + p[-1:]]

    def on_status(self, msg):
        self.nav_active = any(s.status in (1, 2, 3) for s in msg.status_list)
        if not self.nav_active:
            self.path = []

    def check_nav(self):
        proc = self.robot.proc
        if proc is not None and proc.poll() is not None and not self.robot.busy and proc.pid != self.died_pid:
            self.died_pid = proc.pid
            event(f'로봇이 저절로 꺼짐 (종료 코드 {proc.returncode}). 자세한 것은 {LOG}')
        if self.robot.mode == 'nav' and self.nav_ready and not self.place and not self.robot.busy and self.on_ready \
                and self.scan_in('map', 10) is not None and self.lookup('map', 'base_footprint'):
            self.place = 'checking'
            threading.Thread(target=self.on_ready, daemon=True).start()
        if self.robot.mode not in ('nav', 'explore') or not self.robot.running():
            self.nav_ready = self.nav_active = False
            return
        if self.state_cli.service_is_ready():
            self.state_cli.call_async(GetState.Request()).add_done_callback(
                lambda f: setattr(self, 'nav_ready', f.exception() is None and f.result().current_state.id == 3))
        else:
            self.nav_ready = False

    def clear(self):
        """로봇 프로그램을 끄거나 새로 켤 때 이전 값을 지운다."""
        self.tf, self.scan, self.battery, self.map_msg = {}, None, None, None
        self.path, self.nav_active, self.nav_ready, self.nav_text = [], False, False, ''
        self.imu, self.watch, self.moved, self.place = None, MoveWatch(), False, ''
        self.map_version += 1

    def lookup(self, target, frame):
        """frame 의 target 기준 위치 (x, y, yaw). 없으면 None."""
        pose, tf = (0.0, 0.0, 0.0), self.tf
        for _ in range(10):
            if frame == target:
                return pose
            if frame not in tf:
                return None
            frame, t, _ = tf[frame]
            pose = compose(t, pose)
        return None

    # ---------------------------------------------------------------- 보내기
    def publish_cmd(self, v, w):
        m = Twist()
        m.linear.x, m.angular.z = float(v), float(w)
        self.cmd_pub.publish(m)

    def send_drive(self):
        out = self.drive.output(time.monotonic())
        if out is not None:
            self.publish_cmd(*out)

    def cancel_all(self):
        """자율주행 목표를 모두 취소 (RViz 에서 찍은 것도). 미션 / 주차가 떠 있으면 함께."""
        if self.cancel_cli.service_is_ready():
            self.cancel_cli.call_async(CancelGoal.Request())        # 빈 id + 시각 0 = 전부 취소
        for c in self.trigger:
            if c.service_is_ready():
                c.call_async(Trigger.Request())

    def stop(self):
        self.drive.stop(time.monotonic())
        self.publish_cmd(0, 0)
        self.cancel_all()
        self.nav_text = '정지했습니다'

    def go(self, x, y, yaw):
        if not self.nav_ready or not self.nav.server_is_ready():
            raise UiError('자율주행이 아직 준비되지 않았습니다')
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = 'map'
        g.pose.header.stamp = self.get_clock().now().to_msg()
        g.pose.pose.position.x, g.pose.pose.position.y = x, y
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.nav_text = '목표로 이동 중'

        def accepted(f):
            h = f.result() if f.exception() is None else None
            if h is None or not h.accepted:
                self.nav_text = '목표가 거부됐습니다'
                return
            self.goal_handle = h
            h.get_result_async().add_done_callback(lambda r: self.finished(h, r))
        self.nav.send_goal_async(g).add_done_callback(accepted)

    def finished(self, handle, future):
        if handle is not self.goal_handle or future.exception() is not None:
            return                              # 새 목표로 바뀐 뒤 온 이전 결과
        r = future.result()
        if r.status == 4:
            self.nav_text = '도착했습니다'
        elif r.status == 5:
            self.nav_text = '이동을 취소했습니다'
        else:
            code = getattr(r.result, 'error_code', 0)
            self.nav_text = '이동 실패: ' + NAV_ERRORS.get(code, f'Nav2 오류 {code}')
            event(f'{self.nav_text} (번호 {code})')

    def set_pose(self, x, y, yaw, exact=False):
        """고정 지도 (AMCL) 에 위치를 알려 준다. exact: 라이다로 찾은 위치라 오차를 작게 준다."""
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = x, y
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        m.pose.covariance[0] = m.pose.covariance[7] = 0.04 if exact else 0.25
        m.pose.covariance[35] = 0.02 if exact else 0.07
        self.pose_pub.publish(m)
        self.moved, self.watch = False, MoveWatch()
        self.place = 'ok' if exact else ''      # 손으로 찍은 위치는 라이다로 다시 확인한다
        time.sleep(1.0)                         # AMCL 이 옮겨 간 뒤, 틀린 위치에서 표시한 장애물을 지운다
        for c in self.clear_cli:
            if c.service_is_ready():
                c.call_async(ClearEntireCostmap.Request())

    # ---------------------------------------------------------------- 화면용 값
    def state(self):
        now, rb = time.monotonic(), self.robot
        wheels = self.odom_pose() is not None
        lidar = self.scan is not None and now - self.scan_t < FRESH
        frame = 'map' if 'odom' in self.tf else 'odom'
        pose = self.lookup(frame, 'base_footprint') if wheels else None
        xy = self.scan_in(frame, 240) if pose else None
        points = np.round(xy, 2).tolist() if xy is not None else []
        running = rb.running()
        died = rb.proc is not None and not running and not rb.busy
        return {
            'running': running, 'uptime': round(now - rb.since) if running else 0, 'mode': rb.mode, 'mode_text': MODES.get(rb.mode, ''), 'map': rb.map,
            'extend': rb.extend, 'busy': rb.busy, 'died': died,
            'message': rb.message, 'nav_text': self.nav_text, 'nav_ready': self.nav_ready,
            'nav_active': self.nav_active, 'moved': self.moved, 'place': self.place,
            'battery': round(self.battery, 1) if self.battery is not None and now - self.battery_t < FRESH else None,
            'wheels': wheels, 'lidar': lidar, 'pose': [round(v, 3) for v in pose] if pose else None,
            'scan': points, 'path': self.path, 'map_version': self.map_version,
            'has_map': self.map_msg is not None,
        }

    def live_map(self):
        m = self.map_msg
        if m is None:
            raise UiError('아직 지도가 없습니다')
        if self.map_png[0] is not m:
            self.map_png = (m, grid_png(np.frombuffer(m.data, dtype=np.int8).reshape(m.info.height, m.info.width)))
        o = m.info.origin
        return self.map_png[1], {'res': m.info.resolution, 'ox': o.position.x, 'oy': o.position.y,
                                 'w': m.info.width, 'h': m.info.height}


class App:
    """화면의 요청 -> 동작. HTTP 와 분리해 시험하기 쉽게 한다."""

    def __init__(self, node, robot):
        self.node, self.robot = node, robot
        self.zone_lock = threading.Lock()
        self.locate_lock = threading.Lock()
        node.on_ready = self.verify
        self.located_at = None                  # 위치를 찾을 때의 바퀴 위치. 그 뒤 움직였으면 결과를 버린다

    def zones(self, name):
        z = zones.load_zones(map_folder(name))
        return {'keepout': z['keepout'], 'speed': z['speed']}

    def rebuild(self, d, z):
        errs = zones.check_zones(z)
        if errs:
            raise UiError(' / '.join(errs))
        zones.save_zones(d, z)
        paths = zones.build(d, quiet=True)
        if self.robot.running() and self.robot.map == os.path.basename(d):
            zones.reload_servers(self.node, paths, spinning=True)

    def post(self, path, b):  # noqa: C901
        n, rb = self.node, self.robot
        if path == '/api/drive':
            v, w = number(b.get('v'), -1, 1, '속도'), number(b.get('w'), -1, 1, '회전')
            lin, ang = SPEEDS.get(b.get('speed'), SPEEDS['normal'])
            seq = int(number(b.get('seq'), 0, 2 ** 53, '순번'))
            if (v or w) and not rb.running():
                raise UiError('먼저 로봇을 켜세요')
            if n.drive.set(str(b.get('client'))[:40], seq, v * lin, w * ang, time.monotonic()) == 'start':
                if n.nav_active:
                    n.cancel_all()              # 자율주행 명령과 섞이지 않게
                    n.nav_text = '수동 조종으로 자율주행을 취소했습니다'
        elif path == '/api/stop':
            n.stop()
        elif path == '/api/start':
            mode, name = b.get('mode'), b.get('map') or ''
            rb.check(mode, name)
            n.stop()
            update = b.get('update') is not False
            rb.run('모드 바꾸는 중' if rb.running() else '켜는 중', lambda: self.start(mode, name, update=update))
        elif path == '/api/shutdown':
            n.stop()
            rb.run('끄는 중', lambda: self.shutdown(b.get('all') is True))
        elif path == '/api/goal':
            x, y, yaw = self.xyyaw(b)
            if n.moved:
                raise UiError('차가 옮겨진 것 같습니다. 먼저 [내 위치 찾기]를 누르거나 [옮기지 않았음]을 누르세요')
            if rb.mode == 'nav' and n.place != 'ok':
                raise UiError(PLACE_TEXT[n.place])
            self.check_goal(x, y)
            n.go(x, y, yaw)
        elif path == '/api/pose':
            self.apply_pose(self.xyyaw(b), b.get('found') is True)
        elif path == '/api/locate':
            return self.locate()
        elif path == '/api/moved_ok':
            n.moved, n.watch = False, MoveWatch()
        elif path == '/api/place_ok':
            if n.place in ('bad', 'unsure'):
                n.place = 'ok'
                event('위치 확인: 사람이 맞다고 함')
        elif path == '/api/save_map':
            if not rb.running() or not (rb.mode in ('slam', 'explore') or rb.extend):
                raise UiError('지도를 그리는 중일 때만 저장할 수 있습니다')
            name = b.get('name')
            map_folder(name, must_exist=False)
            rb.run('지도 저장 중', lambda: rb.save_map(name, b.get('overwrite') is True))
        elif path == '/api/zone_add':
            d, pts = map_folder(b.get('map')), self.polygon(b.get('points'))
            zone = {'name': str(b.get('name') or '구역')[:30], 'points': pts}
            kind = 'speed' if b.get('kind') == 'speed' else 'keepout'
            if kind == 'speed':
                zone['percent'] = int(number(b.get('percent'), 10, 100, '속도 %'))
            with self.zone_lock:
                z = zones.load_zones(d)
                z[kind].append(zone)
                self.rebuild(d, z)
        elif path.startswith('/api/place_'):
            self.edit_places(path, b)
        elif path.startswith('/api/map_'):
            return self.edit_maps(path, b)
        elif path == '/api/zone_delete':
            d, kind, i = map_folder(b.get('map')), b.get('kind'), b.get('index')
            with self.zone_lock:
                z = zones.load_zones(d)
                if kind not in ('keepout', 'speed') or not isinstance(i, int) or not 0 <= i < len(z[kind]) \
                        or z[kind][i].get('name', '') != b.get('name', ''):
                    raise UiError('구역 목록이 바뀌었습니다. 다시 시도하세요')
                z[kind].pop(i)
                self.rebuild(d, z)
        else:
            return None
        return {'ok': True}

    # ---------------------------------------------------------------- 장소, 지도 관리
    def edit_places(self, path, b):
        d, n, rb = map_folder(b.get('map')), self.node, self.robot
        with self.zone_lock:
            if path == '/api/place_delete':
                maps.delete_place(d, b.get('name'))
            elif path == '/api/place_add':
                if b.get('here') is True:
                    pose = n.lookup('map', 'base_footprint') if n.odom_pose() else None
                    if rb.mode != 'nav' or not rb.running() or rb.map != b.get('map') or n.place != 'ok' or n.moved or not pose:
                        raise UiError('이 지도로 자율주행을 켜고 위치가 확인된 뒤에 저장할 수 있습니다')
                    if n.nav_active or n.drive.owner is not None:
                        raise UiError('차를 멈춘 뒤에 저장하세요')
                else:
                    pose = self.xyyaw(b)
                maps.add_place(d, b.get('name'), *pose, overwrite=b.get('overwrite') is True)
            else:
                raise UiError('알 수 없는 요청입니다')

    def edit_maps(self, path, b):
        rb, name = self.robot, b.get('map')
        with self.zone_lock:
            if rb.busy:
                raise UiError(f'먼저 진행 중인 작업이 끝나야 합니다: {rb.busy}')
            if name is not None and rb.running() and rb.map == name:
                raise UiError('지금 이 지도로 로봇이 켜져 있습니다. 로봇을 끄고 하세요')
            if path == '/api/map_rename':
                maps.rename(name, b.get('new'))
                event(f'지도 이름 변경: {name} -> {b.get("new")}')
            elif path == '/api/map_delete':
                maps.to_trash(name)
                event(f'지도를 휴지통으로: {name}')
            elif path == '/api/map_restore':
                maps.restore(b.get('id'))
                event(f'지도 복구: {b.get("id")}')
            elif path == '/api/map_purge':
                maps.purge(b.get('id'))
                event(f'지도 완전히 삭제: {b.get("id")}')
            elif path == '/api/map_erase':
                n = maps.erase(map_folder(name), self.polygon(b.get('points')))
                event(f'지도 점 지우기: {name} {n}칸')
                return {'ok': True, 'cells': n}
            elif path == '/api/map_undo':
                maps.undo_erase(map_folder(name))
                event(f'지도 점 지우기 되돌림: {name}')
            else:
                raise UiError('알 수 없는 요청입니다')
        return {'ok': True}

    @staticmethod
    def polygon(pts):
        if not isinstance(pts, list) or not 3 <= len(pts) <= 50 or not all(isinstance(p, list) and len(p) == 2 for p in pts):
            raise UiError('꼭짓점을 3개 이상 찍으세요')
        pts = [[round(number(v, -1000, 1000, '좌표'), 3) for v in p] for p in pts]
        return zones.order_points(pts) if zones.self_intersects(pts) else pts

    def start(self, mode, name, pose=None, update=True):
        if self.robot.running():
            self.robot.stop_now()
        self.node.clear()
        text = self.robot.start(mode, name, pose, update)
        event(f'로봇 켬: {mode} {name if mode == "nav" else ""}' + (' 위치 %.2f %.2f %.2f' % pose if pose else ''))
        return text

    # ---------------------------------------------------------------- 위치 찾기
    def locator(self):
        """저장된 지도 파일로 찾는다. 화면의 지도는 이어 그리는 중이면 틀린 위치에서 그린 벽이 섞여 있다."""
        d = map_folder(self.robot.map)
        i = zones.read_map_info(d)
        g = np.array(Image.open(os.path.join(d, 'map.pgm')).convert('L'))[::-1]
        return locate.Locator(np.where(g < 50, 100, np.where(g > 250, 0, -1)), i['res'], i['ox'], i['oy'])

    def verify(self):
        """켠 뒤 한 번, 지금 위치에서 라이다가 저장된 지도와 맞는지 본다. 맞기 전에는 목표를 받지 않는다."""
        n, proc = self.node, self.robot.proc
        result, note = 'unsure', ''
        try:
            with self.locate_lock:
                pose, points = n.lookup('map', 'base_footprint'), n.scan_in('base_footprint', 720)
                if pose and points is not None:
                    result, here, best = self.locator().check(pose, points)
                    note = ' (여기 %.2f' % here + (', 더 맞는 곳 %.2f %.2f %.2f 점수 %.2f)' % best if best else ')')
        except Exception as e:  # noqa: BLE001  확인에 실패해도 화면은 계속 돌아야 한다
            note = f' ({type(e).__name__}: {e})'
        if proc is self.robot.proc and n.place == 'checking':   # 그 사이 다시 켰거나 위치를 맞췄으면 버린다
            n.place = result
            event(f'켤 때 위치 확인: {result}{note}')

    def ready_to_locate(self):
        n, rb = self.node, self.robot
        if rb.mode != 'nav' or not rb.running():
            raise UiError('저장된 지도로 자율주행을 켠 뒤에 쓸 수 있습니다')
        if rb.busy:
            raise UiError(f'먼저 진행 중인 작업이 끝나야 합니다: {rb.busy}')
        if n.nav_active or n.drive.owner is not None:
            raise UiError('차를 멈춘 뒤에 다시 누르세요')

    def locate(self):
        self.ready_to_locate()
        n = self.node
        spot, points = n.odom_pose(), n.scan_in('base_footprint', 720)
        if spot is None or points is None:
            raise UiError('바퀴나 라이다 신호가 없습니다. 잠시 뒤 다시 누르세요')
        if not self.locate_lock.acquire(blocking=False):
            raise UiError('이미 찾는 중입니다')
        try:
            t = time.monotonic()
            found = self.locator().search(points)
        except ValueError as e:
            raise UiError(f'위치를 찾지 못했습니다: {e}')
        finally:
            self.locate_lock.release()
        event(f'내 위치 찾기 {time.monotonic() - t:.1f} 초: ' + (', '.join('(%.2f %.2f %.2f 점수 %.2f)' % f for f in found) or '없음'))
        if not found:
            raise UiError('지도와 맞는 곳을 찾지 못했습니다. 벽이 잘 보이는 곳으로 1~2 m 옮겨 다시 눌러 보세요')
        self.located_at = spot
        return {'ok': True, 'sure': locate.is_sure(found), 'found': [[round(v, 4) for v in f] for f in found],
                'points': np.round(points[::3], 2).tolist()}

    def apply_pose(self, pose, found):
        self.ready_to_locate()
        n, rb = self.node, self.robot
        if found:
            a, b = self.located_at, n.odom_pose()
            if a is None or b is None or math.hypot(a[0] - b[0], a[1] - b[1]) > 0.03 or abs(locate.turn(a[2] - b[2])) > 0.05:
                raise UiError('위치를 찾은 뒤 차가 움직였습니다. [내 위치 찾기]를 다시 누르세요')
        if not rb.extend:
            n.set_pose(*pose, exact=found)
            return
        points = n.scan_in('base_footprint', 720)
        if points is not None:                  # 손으로 찍은 위치는 둘레에서 라이다가 더 잘 맞는 곳으로 다듬는다
            loc, p = self.locator(), locate.thin(points)
            better = loc.refine(pose, p, xy=0.3, ang=math.radians(10), rounds=7) if len(p) >= locate.MIN_POINTS else pose
            if len(p) >= locate.MIN_POINTS and loc.score(better, p) >= max(locate.MIN_SCORE, loc.score(pose, p)):
                pose = tuple(float(v) for v in better)
        name = rb.map                           # 이어 그리기는 위치만 바꿀 수 없어, 저장된 지도에서 그 위치로 다시 켠다
        rb.run('찾은 위치에서 다시 켜는 중', lambda: self.start('nav', name, pose))

    def shutdown(self, everything):
        text = self.robot.stop_now(include_external=everything)
        self.node.clear()
        event('로봇 끔: 화면의 끄기 버튼')
        return text

    def check_goal(self, x, y):
        """막힌 목표는 보내지 않는다. 보내면 Nav2 가 포기할 때까지 약 30 초 동안 회전과 후진을 반복한다."""
        m = self.node.map_msg
        if m is not None:
            a = np.array(m.data, dtype=np.int8).reshape(m.info.height, m.info.width)
            if blocked(a, m.info.resolution, m.info.origin.position.x, m.info.origin.position.y, x, y):
                raise UiError('벽이나 장애물에 너무 가까운 곳입니다. 다른 곳을 찍으세요')
        if self.robot.map:
            d = map_folder(self.robot.map)
            mask = os.path.join(d, 'keepout.pgm')
            if os.path.isfile(mask):
                i = zones.read_map_info(d)
                if blocked(np.array(Image.open(mask))[::-1], i['res'], i['ox'], i['oy'], x, y, 0.0):
                    raise UiError('진입 금지 구역 안입니다. 다른 곳을 찍으세요')

    @staticmethod
    def xyyaw(b):
        return (number(b.get('x'), -1000, 1000, 'x'), number(b.get('y'), -1000, 1000, 'y'),
                number(b.get('yaw'), -7, 7, '방향'))

    def get(self, path, name):
        """(내용, 형식, 추가 머리글)."""
        js = 'application/json; charset=utf-8'
        if path == '/api/state':
            return json.dumps(self.node.state()).encode(), js, {}
        if path == '/api/info':
            ext = self.robot.external()
            return json.dumps({'maps': list_maps(), 'external': len(ext)}).encode(), js, {}
        if path == '/api/zones':
            return json.dumps(self.zones(name)).encode(), js, {}
        if path == '/api/places':
            return json.dumps({'places': maps.load_places(map_folder(name))}).encode(), js, {}
        if path == '/api/maps':
            return json.dumps(maps.details()).encode(), js, {}
        if path == '/api/log':
            text = ''
            if os.path.isfile(LOG):
                with open(LOG, 'rb') as f:
                    f.seek(max(0, os.path.getsize(LOG) - 12000))
                    text = f.read().decode(errors='replace')
            events = ''
            if os.path.isfile(EVENTS):
                with open(EVENTS, encoding='utf-8', errors='replace') as f:
                    events = ''.join(f.readlines()[-15:])
            return json.dumps({'log': text, 'events': events}).encode(), js, {}
        if path == '/api/map':
            if name:
                d = map_folder(name)
                info = zones.read_map_info(d)
                buf = io.BytesIO()
                Image.open(os.path.join(d, 'map.pgm')).convert('L').save(buf, 'PNG', compress_level=1)
                return buf.getvalue(), 'image/png', {'X-Map-Info': json.dumps(info)}
            png, info = self.node.live_map()
            return png, 'image/png', {'X-Map-Info': json.dumps(info)}
        return None


def load_pin():
    if os.path.isfile(PIN_FILE):
        with open(PIN_FILE) as f:
            pin = f.read().strip()
        if len(pin) >= 4:
            return pin
    os.makedirs(os.path.dirname(PIN_FILE), exist_ok=True)
    pin = f'{secrets.randbelow(10 ** 6):06d}'
    fd = os.open(PIN_FILE, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, 'w') as f:
        f.write(pin + '\n')
    return pin


def make_handler(app, pin, page):
    fails = {}                                  # 기기 주소 -> [틀린 횟수, 잠금이 풀리는 시각]
    guard = threading.Lock()

    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'
        timeout = 30

        def log_message(self, *_):
            pass

        def reply(self, code, body, kind='application/json; charset=utf-8', extra=None):
            if isinstance(body, dict):
                body = json.dumps(body).encode()
            self.send_response(code)
            self.send_header('Content-Type', kind)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Frame-Options', 'DENY')
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def allowed(self):
            """PIN 확인. 5번 틀리면 30초 동안 틀린 PIN 을 더 받지 않는다. 머리글이라 다른 사이트가 대신 보낼 수 없다."""
            got = self.headers.get('X-DD-Pin', '')
            with guard:                         # 기기별로 잠근다: 남이 틀려도 내 정지 버튼은 막히지 않게
                rec = fails.setdefault(self.client_address[0], [0, 0.0])
                locked = time.monotonic() < rec[1]
                ok = hmac.compare_digest(got.encode(), pin.encode()) and not locked
                if ok:
                    rec[0] = 0
                elif got and not locked:
                    rec[0] += 1
                    if rec[0] >= 5:
                        rec[0], rec[1] = 0, time.monotonic() + 30
            if not ok:
                self.close_connection = True
                self.reply(401, {'error': '30초 뒤에 다시 입력하세요' if locked else 'PIN 이 맞지 않습니다'})
            return ok

        def do_GET(self):
            path, _, query = self.path.partition('?')
            if path == '/':
                with open(page, 'rb') as f:
                    return self.reply(200, f.read(), 'text/html; charset=utf-8')
            if not path.startswith('/api/'):
                return self.reply(404, {'error': '없는 주소'})
            if self.allowed():
                self.handle_api(lambda: app.get(path, query[5:] if query.startswith('name=') else ''))

        def do_POST(self):
            try:
                size = int(self.headers.get('Content-Length', ''))
            except ValueError:
                size = -1
            if not 0 <= size <= 65536:
                self.close_connection = True
                return self.reply(400, {'error': '잘못된 요청'})
            raw = self.rfile.read(size)
            if not self.allowed():
                return
            try:
                body = json.loads(raw or b'{}')
            except ValueError:
                body = None
            if not isinstance(body, dict):
                return self.reply(400, {'error': '잘못된 요청'})
            self.handle_api(lambda: app.post(self.path, body))

        def handle_api(self, func):
            try:
                r = func()
            except (UiError, SystemExit) as e:
                return self.reply(409, {'error': str(e)})
            except Exception as e:  # noqa: BLE001
                return self.reply(500, {'error': f'{type(e).__name__}: {e}'})
            if r is None:
                return self.reply(404, {'error': '없는 주소'})
            if isinstance(r, dict):
                return self.reply(200, r)
            self.reply(200, r[0], r[1], r[2])

    return Handler


class Server(ThreadingHTTPServer):
    daemon_threads = True

    def handle_error(self, request, client_address):
        pass                                    # 휴대폰이 연결을 끊는 것은 정상


def main(args=None):
    ap = argparse.ArgumentParser(description='실차 조작 웹 화면')
    ap.add_argument('--port', type=int, default=8080)
    a, _ = ap.parse_known_args(args)
    pin = load_pin()
    page = os.path.join(get_package_share_directory('dd_ui'), 'web', 'index.html')
    ip = (subprocess.run(['hostname', '-I'], capture_output=True, text=True).stdout.split() or ['<Pi 주소>'])[0]
    try:
        server = Server(('0.0.0.0', a.port), None)
    except OSError:
        raise SystemExit(f'웹 화면이 이미 켜져 있습니다. 브라우저로 여세요: http://{ip}:{a.port}  (PIN: {pin})') from None
    robot = RobotProcess()
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = UiNode(robot)
    server.RequestHandlerClass = make_handler(App(node, robot), pin, page)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    event(f'웹 화면 켜짐 (pid {os.getpid()})')
    print(f'\n  주소: http://{ip}:{a.port}\n  PIN : {pin}\n', flush=True)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    why = []

    def quit_signal(num, _):
        why.append(signal.Signals(num).name)
        raise KeyboardInterrupt
    # HUP: 터미널이 닫힘. 처리하지 않으면 화면만 죽고 로봇은 조작할 방법 없이 계속 돈다
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, quit_signal)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, signal.SIG_IGN)
        text = {'SIGINT': 'Ctrl-C', 'SIGHUP': '터미널이 닫힘', 'SIGTERM': '종료 요청 (서비스 중지 / Pi 종료)'}
        event(f'웹 화면 꺼짐: {text.get(why[0], why[0]) if why else "오류"}' + (' -> 로봇도 끔' if robot.running() else ''))
        node.publish_cmd(0, 0)
        if robot.running():
            try:
                robot.stop_now()
            except UiError as e:
                event(str(e))
        server.shutdown()
        node.inbox.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
