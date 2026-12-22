"""Waveshare General Driver for Robots (ESP32) <-> ROS 2 베이스 드라이버.

시뮬레이션에서 Gazebo DiffDrive 플러그인 + IMU 센서가 하던 일을 실제 보드로 대신한다.

    /cmd_vel (Twist)  ->  {"T":13,"X":<m/s>,"Z":<rad/s>}  ->  ESP32 (UART, JSON 한 줄)
    ESP32 피드백 {"T":1001, "odl","odr", "ax".."gz", "v", ...}
        -> /odom (Odometry) + TF odom -> base_footprint
        -> /imu/data (Imu, 가속도 + 각속도. orientation 은 없음)
        -> /battery (BatteryState, 전압)
    OLED (HAT 의 I2C 단자, ESP32 가 구동) <- {"T":4,"st":상태,"ip":..,"ldr":라이다 Hz,"txt":마지막 줄}
        배터리, 서보, 경고 화면은 펌웨어가 직접 만든다. 여기서는 Pi 만 아는 것을 1 초마다 보낸다
        마지막 줄: 위치 / 남은 거리 / 미션 단계 (/oled_text 로 받은 글이 있으면 그것. 영어만 보인다)

보드에는 이 저장소의 firmware/dd_hat 을 올려야 한다 (Waveshare 공장 펌웨어는 odl/odr 를 보내지 않는다).

피드백 단위 (firmware/dd_hat):
    ms       : ESP32 가 켜진 뒤 시간. 줄어들면 보드가 재부팅된 것
    odl, odr : 바퀴 누적 주행거리 cm (odom_scale=0.01). 서보가 응답하지 않으면 빠진다
    ax..az   : raw * 9.8 / 8192  -> m/s^2   (±4 g)
    gx..gz   : raw * pi / (16.4*180) -> rad/s (±2000 dps)
    v        : raw / 100 -> V

실행:
    ros2 run dd_base base_driver --ros-args -p port:=/dev/serial0
"""
import json
import math
import signal
import subprocess
import time

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import BatteryState, Imu, LaserScan
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

try:
    import serial
except ImportError:  # pragma: no cover
    serial = None

try:                                        # OLED 의 남은 거리 표시용. 없어도 동작한다
    from nav2_msgs.action import NavigateToPose
except ImportError:
    NavigateToPose = None
try:
    from dd_interfaces.action import GoToGoal
except ImportError:
    GoToGoal = None

# /mission/state 의 state -> OLED 마지막 줄 ({t} = 테이블 번호)
MISSION_TEXT = {
    'NAV_TO_STANDBY': 'T{t} MOVING', 'PRECISION_PARKING': 'T{t} PARKING', 'UNDOCKING': 'T{t} LEAVING',
    'RETURNING_HOME': 'GOING HOME', 'FAILSAFE': 'FAILSAFE STOP', 'DONE': 'MISSION DONE', 'ERROR': 'MISSION ERROR',
}
G = 9.8
ACCEL_SCALE = G / 8192.0                    # raw -> m/s^2
GYRO_SCALE = math.pi / (16.4 * 180.0)       # raw -> rad/s


def yaw_to_quaternion(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class BaseDriver(Node):

    def __init__(self):
        super().__init__('base_driver')
        p = self.declare_parameter
        # ---- 시리얼 ----
        self.port = p('port', '/dev/serial0').value          # Pi 4 GPIO UART (USB 로 연결하면 /dev/ttyUSB0)
        self.baud = p('baud', 115200).value
        self.startup_cmds = p('startup_cmds', ['']).value    # 시작할 때 보낼 JSON 문자열 목록
        # ---- 기구 ----
        self.wheel_sep = p('wheel_separation', 0.19).value   # 좌우 바퀴 중심 사이 거리 (m)
        self.odom_scale = p('odom_scale', 0.01).value        # odl/odr raw -> m
        self.invert_left = p('invert_left', False).value     # 엔코더 부호가 반대면 true
        self.invert_right = p('invert_right', False).value
        self.yaw_source = p('yaw_source', 'wheels').value    # wheels / imu (자이로 z 적분)
        self.max_jump = p('max_jump', 0.5).value             # 한 프레임 이동이 이보다 크면 리셋으로 보고 무시
        # ---- 속도 명령 ----
        self.max_linear = p('max_linear', 0.5).value
        self.max_angular = p('max_angular', 2.0).value
        self.cmd_timeout = p('cmd_timeout', 0.5).value       # 이 시간 동안 /cmd_vel 이 없으면 정지
        self.cmd_rate = p('cmd_rate', 20.0).value            # 명령 재전송 주기 (Hz)
        # ---- 프레임 / 발행 ----
        self.odom_frame = p('odom_frame', 'odom').value
        self.base_frame = p('base_frame', 'base_footprint').value
        self.imu_frame = p('imu_frame', 'base_link').value
        self.publish_tf = p('publish_tf', True).value
        self.imu_flip_z = p('imu_flip_z', False).value       # 보드를 뒤집어 달았으면 true (z 축 반전)
        # ---- OLED ----
        self.oled = p('oled', True).value                    # HAT OLED 에 상태 표시
        self.oled_period = p('oled_period', 1.0).value       # s

        self.odom_pub = self.create_publisher(Odometry, 'odom', 20)
        self.imu_pub = self.create_publisher(Imu, 'imu/data', 50)
        self.bat_pub = self.create_publisher(BatteryState, 'battery', 5)
        self.tf_pub = TransformBroadcaster(self) if self.publish_tf else None
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd_vel, 10)

        # 상태
        self.x = self.y = self.yaw = 0.0
        self.last_odl = self.last_odr = None
        self.last_stamp = None
        self.last_ms = None
        self.cmd = (0.0, 0.0)
        self.cmd_time = None
        self.sent_zero = True
        self.rx_buf = b''
        self.bad_lines = 0
        self.voltage = None
        self.bat_time = 0.0
        self.scan_count = 0
        self.oled_msg = ''
        self.lidar_seen = False
        self.nav_fb = None                                    # (받은 시각, 메시지 형식, 아직 풀지 않은 내용)
        self.mission = (0.0, '', None)                        # (받은 시각, state, 테이블 번호)
        self.mission_since = 0.0                              # 지금 state 가 된 시각

        self.ser = self.open_serial()
        for c in self.startup_cmds:
            if c:
                self.write_raw(c)
        self.create_timer(0.005, self.read_serial)            # 200 Hz 로 수신 버퍼 비움
        self.create_timer(1.0 / self.cmd_rate, self.send_cmd)
        if self.oled:
            self.create_subscription(LaserScan, 'scan', self.on_scan, 10)
            self.create_subscription(String, 'oled_text', self.on_oled_text, 10)
            self.create_subscription(String, 'mission/state', self.on_mission, 10)
            for topic, action in (('navigate_to_pose', NavigateToPose), ('go_to_goal', GoToGoal)):
                if action is not None:                        # 초당 수십 번 오므로 풀지 않고 마지막 것만 둔다
                    kind = action.Impl.FeedbackMessage
                    self.create_subscription(kind, f'{topic}/_action/feedback',
                                             lambda raw, k=kind: self.on_nav_feedback(k, raw), 10, raw=True)
            self.create_timer(self.oled_period, self.update_oled)
        self.get_logger().info(
            f'시리얼 {self.port}@{self.baud}, 바퀴 간격 {self.wheel_sep} m, '
            f'odom_scale {self.odom_scale}, yaw={self.yaw_source}')

    # ------------------------------------------------------------ 시리얼
    def open_serial(self):
        if serial is None:
            raise RuntimeError('pyserial 이 없습니다: sudo apt install python3-serial')
        try:
            # exclusive: 드라이버가 둘 켜지면 보드 신호를 나눠 읽어 둘 다 망가진다 -> 두 번째는 여기서 실패시킨다
            return serial.Serial(self.port, self.baud, timeout=0, exclusive=True)
        except serial.SerialException as e:
            raise RuntimeError(
                f'{self.port} 를 열지 못했습니다: {e}\n'
                '  - 이미 켜진 robot.launch.py 가 있으면 먼저 Ctrl-C 로 끄기 (확인: pgrep -af base_driver)\n'
                '  - Pi 4 GPIO UART: raspi-config 에서 serial console 끄고 serial port 켜기\n'
                '  - 권한: sudo usermod -aG dialout $USER (재로그인)') from e

    def write_raw(self, text):
        try:
            self.ser.write((text.strip() + '\n').encode())
        except serial.SerialException as e:
            self.get_logger().error(f'시리얼 쓰기 실패: {e}', throttle_duration_sec=2.0)

    def write_json(self, obj):
        self.write_raw(json.dumps(obj, separators=(',', ':')))

    def read_serial(self):
        try:
            n = self.ser.in_waiting
            if n:
                self.rx_buf += self.ser.read(n)
        except serial.SerialException as e:
            self.get_logger().error(f'시리얼 읽기 실패: {e}', throttle_duration_sec=2.0)
            return
        while b'\n' in self.rx_buf:
            line, self.rx_buf = self.rx_buf.split(b'\n', 1)
            line = line.strip()
            if not line:
                continue
            try:
                msg = json.loads(line.decode('utf-8', errors='ignore'))
            except ValueError:
                self.bad_lines += 1
                continue
            if isinstance(msg, dict) and int(msg.get('T', 0)) == 1001:
                self.on_feedback(msg)
        if len(self.rx_buf) > 4096:                           # 줄바꿈 없는 쓰레기 데이터
            self.rx_buf = b''

    # ------------------------------------------------------------ 속도 명령
    def on_cmd_vel(self, msg):
        v = max(-self.max_linear, min(self.max_linear, msg.linear.x))
        w = max(-self.max_angular, min(self.max_angular, msg.angular.z))
        self.cmd = (v, w)
        self.cmd_time = self.get_clock().now()
        self.send_cmd()

    def send_cmd(self):
        fresh = (self.cmd_time is not None and
                 (self.get_clock().now() - self.cmd_time).nanoseconds * 1e-9 < self.cmd_timeout)
        if fresh:
            v, w = self.cmd
            self.write_json({'T': 13, 'X': round(v, 3), 'Z': round(w, 3)})
            self.sent_zero = (v == 0.0 and w == 0.0)
        elif not self.sent_zero:                              # 명령이 끊김 -> 정지 (watchdog)
            self.write_json({'T': 13, 'X': 0, 'Z': 0})
            self.sent_zero = True

    # ------------------------------------------------------------ 피드백
    def on_feedback(self, m):
        now = self.get_clock().now()
        stamp = now.to_msg()
        gz = float(m.get('gz', 0)) * GYRO_SCALE
        if self.imu_flip_z:
            gz = -gz

        self.publish_imu(m, stamp)
        if 'v' in m:
            self.voltage = float(m['v']) / 100.0
            if time.monotonic() - self.bat_time >= 0.5:       # 2 Hz 면 충분하다 (Pi 부하)
                self.bat_time = time.monotonic()
                bat = BatteryState()
                bat.header.stamp = stamp
                bat.voltage = self.voltage
                bat.present = True
                self.bat_pub.publish(bat)

        ms = m.get('ms')
        if ms is not None:
            if self.last_ms is not None and ms < self.last_ms:
                self.get_logger().warn('ESP32 가 재부팅됐습니다 -> 바퀴 거리 기준점을 다시 잡습니다')
                self.last_odl = self.last_odr = None
            self.last_ms = ms

        if 'odl' not in m or 'odr' not in m:
            self.get_logger().warn(
                f"바퀴 서보 응답 없음 (왼쪽 {m.get('sl', '?')}, 오른쪽 {m.get('sr', '?')}) -> /odom 을 발행하지 않습니다. "
                '12 V 전원과 서보 ID 를 확인하세요', throttle_duration_sec=5.0)
            return
        odl = float(m['odl']) * self.odom_scale * (-1.0 if self.invert_left else 1.0)
        odr = float(m['odr']) * self.odom_scale * (-1.0 if self.invert_right else 1.0)
        if self.last_odl is None:                             # 첫 프레임: 기준점만 잡는다
            self.last_odl, self.last_odr, self.last_stamp = odl, odr, now
            return
        dl, dr = odl - self.last_odl, odr - self.last_odr
        dt = (now - self.last_stamp).nanoseconds * 1e-9
        self.last_odl, self.last_odr, self.last_stamp = odl, odr, now
        if abs(dl) > self.max_jump or abs(dr) > self.max_jump:
            self.get_logger().warn(f'엔코더 값 급변 (dl={dl:.3f}, dr={dr:.3f}) -> ESP32 리셋으로 보고 무시')
            return

        ds = (dl + dr) / 2.0
        dyaw = gz * dt if self.yaw_source == 'imu' else (dr - dl) / self.wheel_sep
        mid = self.yaw + dyaw / 2.0                           # 중점 적분
        self.x += ds * math.cos(mid)
        self.y += ds * math.sin(mid)
        self.yaw = math.atan2(math.sin(self.yaw + dyaw), math.cos(self.yaw + dyaw))
        v = ds / dt if dt > 1e-4 else 0.0
        w = dyaw / dt if dt > 1e-4 else 0.0
        self.publish_odom(stamp, v, w)

    def publish_imu(self, m, stamp):
        if not all(k in m for k in ('ax', 'ay', 'az', 'gx', 'gy', 'gz')):
            return
        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = self.imu_frame
        s = -1.0 if self.imu_flip_z else 1.0
        imu.linear_acceleration.x = float(m['ax']) * ACCEL_SCALE
        imu.linear_acceleration.y = float(m['ay']) * ACCEL_SCALE * s
        imu.linear_acceleration.z = float(m['az']) * ACCEL_SCALE * s
        imu.angular_velocity.x = float(m['gx']) * GYRO_SCALE
        imu.angular_velocity.y = float(m['gy']) * GYRO_SCALE * s
        imu.angular_velocity.z = float(m['gz']) * GYRO_SCALE * s
        imu.orientation_covariance[0] = -1.0                  # orientation 없음
        imu.angular_velocity_covariance = [0.0004, 0., 0., 0., 0.0004, 0., 0., 0., 0.0004]
        imu.linear_acceleration_covariance = [0.04, 0., 0., 0., 0.04, 0., 0., 0., 0.04]
        self.imu_pub.publish(imu)

    def publish_odom(self, stamp, v, w):
        q = yaw_to_quaternion(self.yaw)
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        (odom.pose.pose.orientation.x, odom.pose.pose.orientation.y,
         odom.pose.pose.orientation.z, odom.pose.pose.orientation.w) = q
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = w
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.01                                 # x, y
        cov[14] = cov[21] = cov[28] = 1e6                      # z, roll, pitch (안 씀)
        cov[35] = 0.03                                         # yaw
        odom.pose.covariance = cov
        odom.twist.covariance = cov
        self.odom_pub.publish(odom)

        if self.tf_pub:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = self.x
            t.transform.translation.y = self.y
            (t.transform.rotation.x, t.transform.rotation.y,
             t.transform.rotation.z, t.transform.rotation.w) = q
            self.tf_pub.sendTransform(t)

    # ------------------------------------------------------------ OLED
    def on_scan(self, _msg):
        self.scan_count += 1
        self.lidar_seen = True

    def on_oled_text(self, msg):
        self.oled_msg = msg.data

    @staticmethod
    def ip_address():
        try:
            out = subprocess.run(['hostname', '-I'], capture_output=True, text=True, timeout=1).stdout.split()
            return out[0] if out else 'no network'
        except (OSError, subprocess.SubprocessError):
            return '?'

    def on_nav_feedback(self, kind, raw):
        self.nav_fb = (time.monotonic(), kind, raw)

    def on_mission(self, msg):
        try:
            st = json.loads(msg.data)
            state, table = str(st.get('state', '')), st.get('table')
        except (ValueError, AttributeError):
            return
        now = time.monotonic()
        if state != self.mission[1]:
            self.mission_since = now
        self.mission = (now, state, table)

    def activity(self):
        """지금 하는 일 -> (상태 8글자 이내, 마지막 줄)."""
        now = time.monotonic()
        pose = f'X{self.x:+.2f} Y{self.y:+.2f} {math.degrees(self.yaw):+.0f}'
        rx, state, table = self.mission
        if now - rx < 1.5 and state in MISSION_TEXT:
            text = MISSION_TEXT[state].format(t=table)
            if state not in ('DONE', 'ERROR'):
                return 'MISSION', text
            if now - self.mission_since < 15.0:               # 끝난 결과는 15 초만 보여 준다
                return 'READY', text
        if self.nav_fb and now - self.nav_fb[0] < 1.5:
            fb = deserialize_message(self.nav_fb[2], self.nav_fb[1]).feedback
            return 'NAV', f'GOAL {fb.distance_remaining:.1f}m'
        if self.sent_zero:
            return 'READY', pose
        teleop = any('teleop' in i.node_name for i in self.get_publishers_info_by_topic('cmd_vel'))
        return ('MANUAL' if teleop else 'MOVING'), pose

    def update_oled(self):
        hz = round(self.scan_count / self.oled_period) if self.lidar_seen else -1     # -1: 아직 못 봄, 0: 끊김
        self.scan_count = 0
        state, text = self.activity()
        text = (self.oled_msg or text).encode('ascii', 'replace').decode()            # 화면 글꼴에 한글이 없다
        self.write_json({'T': 4, 'st': state, 'ip': self.ip_address(), 'ldr': hz, 'txt': text[:21]})

    def stop(self):
        for _ in range(3):
            self.write_json({'T': 13, 'X': 0, 'Z': 0})
        if self.oled:
            self.write_json({'T': -3})                         # OLED 를 WAIT ROS 로


def main():
    rclpy.init()
    node = BaseDriver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Ctrl-C 는 터미널과 launch 에서 두 번 들어온다. 정지 명령을 다 보낼 때까지 추가 신호는 무시
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
