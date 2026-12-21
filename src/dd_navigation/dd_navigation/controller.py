"""Go-to-Goal 공통 로직: 현재 위치 읽기(TF) + P제어 속도 계산.

토픽 방식 노드와 action server가 함께 사용한다.
"""
import math
import time

from geometry_msgs.msg import Twist
from rclpy.duration import Duration
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def normalize_angle(a):
    """각도를 -pi ~ pi 범위로."""
    return math.atan2(math.sin(a), math.cos(a))


class GoalController:
    """노드에 붙여 쓰는 Go-to-Goal 제어기."""

    def __init__(self, node):
        self.node = node
        # ----- 파라미터 -----
        node.declare_parameter('global_frame', 'map')       # 목표 좌표 기준 (SLAM 없으면 odom)
        node.declare_parameter('robot_frame', 'base_footprint')
        node.declare_parameter('k_linear', 0.5)
        node.declare_parameter('k_angular', 1.5)
        node.declare_parameter('max_linear', 0.3)            # m/s
        node.declare_parameter('max_angular', 1.0)           # rad/s
        node.declare_parameter('goal_tolerance', 0.05)       # m
        node.declare_parameter('heading_threshold', 0.4)     # rad, 이보다 틀어지면 제자리 회전
        # 앞 장애물 정지 (실차용). 이 제어기는 돌아가지 못하고, 막히면 치워질 때까지 기다린다
        node.declare_parameter('stop_distance', 0.0)         # m, 앞면 ~ 장애물이 이보다 가까우면 전진 안 함. 0 = 끔
        node.declare_parameter('half_length', 0.075)         # m, 바퀴 축 ~ 앞면
        node.declare_parameter('half_width', 0.13)           # m, 살필 폭의 절반 (바퀴 포함 반폭 + 여유)
        node.declare_parameter('laser_x', 0.045)             # m, 바퀴 축 ~ 라이다

        p = lambda n: node.get_parameter(n).value
        self.global_frame = p('global_frame')
        self.robot_frame = p('robot_frame')
        self.k_lin, self.k_ang = p('k_linear'), p('k_angular')
        self.max_lin, self.max_ang = p('max_linear'), p('max_angular')
        self.tolerance = p('goal_tolerance')
        self.heading_th = p('heading_threshold')

        self.stop_dist = p('stop_distance')
        self.half_length, self.half_width, self.laser_x = p('half_length'), p('half_width'), p('laser_x')
        self.front_gap, self.scan_time = None, None
        if self.stop_dist > 0.0:
            node.create_subscription(LaserScan, '/scan', self.on_scan, 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, node)
        self.cmd_pub = node.create_publisher(Twist, '/cmd_vel', 10)

    def get_pose(self):
        """TF global_frame -> robot_frame 에서 (x, y, yaw). 실패 시 None."""
        try:
            t = self.tf_buffer.lookup_transform(
                self.global_frame, self.robot_frame, Time(),
                timeout=Duration(seconds=0.1))
        except Exception as e:  # noqa: BLE001
            self.node.get_logger().warn(f'TF 대기 중: {e}', throttle_duration_sec=2.0)
            return None
        tr = t.transform
        return tr.translation.x, tr.translation.y, yaw_from_quaternion(tr.rotation)

    def on_scan(self, msg):
        """로봇 폭만큼의 앞쪽 통로에서 앞면 ~ 가장 가까운 점 거리."""
        gap = float('inf')
        for i, r in enumerate(msg.ranges):
            if not msg.range_min < r < msg.range_max:        # inf / nan 도 걸러진다
                continue
            a = msg.angle_min + i * msg.angle_increment
            x = self.laser_x + r * math.cos(a)
            if x > self.half_length and abs(r * math.sin(a)) < self.half_width:
                gap = min(gap, x - self.half_length)
        self.front_gap, self.scan_time = gap, time.monotonic()

    def blocked(self):
        """앞이 막혔거나 라이다가 끊겼으면 이유, 아니면 None."""
        if self.stop_dist <= 0.0:
            return None
        if self.scan_time is None or time.monotonic() - self.scan_time > 1.0:
            return '라이다 /scan 이 들어오지 않음'
        if self.front_gap < self.stop_dist:
            return f'앞 {self.front_gap * 100:.0f} cm 에 장애물'
        return None

    def compute(self, pose, gx, gy):
        """P제어. 반환: (남은 거리, Twist)."""
        x, y, yaw = pose
        dx, dy = gx - x, gy - y
        dist = math.hypot(dx, dy)
        heading_err = normalize_angle(math.atan2(dy, dx) - yaw)

        cmd = Twist()
        if dist < self.tolerance:
            return dist, cmd                                   # 도착: 정지
        cmd.angular.z = max(-self.max_ang, min(self.max_ang, self.k_ang * heading_err))
        if abs(heading_err) < self.heading_th:                 # 방향이 맞을 때만 전진
            why = self.blocked()
            if why:
                self.node.get_logger().warn(f'정지: {why}', throttle_duration_sec=2.0)
            else:
                cmd.linear.x = min(self.max_lin, self.k_lin * dist)
        return dist, cmd

    def stop(self):
        # Ctrl-C 로 종료할 때는 rclpy 가 먼저 꺼져 있어 보낼 수 없다 (그때는 조용히 넘어감).
        if self.node.context.ok():
            self.cmd_pub.publish(Twist())
