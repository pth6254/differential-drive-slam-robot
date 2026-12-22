"""LDROBOT DTOF 라이다 (LD06 / LD19 / STL-19P = Waveshare D500) -> sensor_msgs/LaserScan.

라이다를 Raspberry Pi USB 에 직접 연결해 쓴다 (CP2102, 230400 bps).

패킷 (47 바이트, little endian):
    0x54 0x2C | speed(2, deg/s) | start_angle(2, 0.01 deg) | 12 x [distance(2, mm) intensity(1)]
    | end_angle(2, 0.01 deg) | timestamp(2, ms) | crc8(1)
라이다 각도는 위에서 볼 때 시계 방향으로 증가한다. ROS 는 반시계 방향이므로 reverse:=true (기본) 로 뒤집는다.

한 바퀴 분량의 점을 모아 angle_resolution 간격의 고정 길이 LaserScan (-pi ~ pi) 으로 발행한다.
한 칸에 여러 점이 들어오면 가까운 점을 남긴다.

    ros2 run dd_base ld_lidar --ros-args -p port:=/dev/dd_lidar
"""
import math
import struct

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan

try:
    import serial
except ImportError:  # pragma: no cover
    serial = None

PKT_LEN = 47
HEADER = b'\x54\x2c'
POINTS_PER_PKT = 12

CRC_TABLE = [
    0x00, 0x4d, 0x9a, 0xd7, 0x79, 0x34, 0xe3, 0xae, 0xf2, 0xbf, 0x68, 0x25, 0x8b, 0xc6, 0x11, 0x5c,
    0xa9, 0xe4, 0x33, 0x7e, 0xd0, 0x9d, 0x4a, 0x07, 0x5b, 0x16, 0xc1, 0x8c, 0x22, 0x6f, 0xb8, 0xf5,
    0x1f, 0x52, 0x85, 0xc8, 0x66, 0x2b, 0xfc, 0xb1, 0xed, 0xa0, 0x77, 0x3a, 0x94, 0xd9, 0x0e, 0x43,
    0xb6, 0xfb, 0x2c, 0x61, 0xcf, 0x82, 0x55, 0x18, 0x44, 0x09, 0xde, 0x93, 0x3d, 0x70, 0xa7, 0xea,
    0x3e, 0x73, 0xa4, 0xe9, 0x47, 0x0a, 0xdd, 0x90, 0xcc, 0x81, 0x56, 0x1b, 0xb5, 0xf8, 0x2f, 0x62,
    0x97, 0xda, 0x0d, 0x40, 0xee, 0xa3, 0x74, 0x39, 0x65, 0x28, 0xff, 0xb2, 0x1c, 0x51, 0x86, 0xcb,
    0x21, 0x6c, 0xbb, 0xf6, 0x58, 0x15, 0xc2, 0x8f, 0xd3, 0x9e, 0x49, 0x04, 0xaa, 0xe7, 0x30, 0x7d,
    0x88, 0xc5, 0x12, 0x5f, 0xf1, 0xbc, 0x6b, 0x26, 0x7a, 0x37, 0xe0, 0xad, 0x03, 0x4e, 0x99, 0xd4,
    0x7c, 0x31, 0xe6, 0xab, 0x05, 0x48, 0x9f, 0xd2, 0x8e, 0xc3, 0x14, 0x59, 0xf7, 0xba, 0x6d, 0x20,
    0xd5, 0x98, 0x4f, 0x02, 0xac, 0xe1, 0x36, 0x7b, 0x27, 0x6a, 0xbd, 0xf0, 0x5e, 0x13, 0xc4, 0x89,
    0x63, 0x2e, 0xf9, 0xb4, 0x1a, 0x57, 0x80, 0xcd, 0x91, 0xdc, 0x0b, 0x46, 0xe8, 0xa5, 0x72, 0x3f,
    0xca, 0x87, 0x50, 0x1d, 0xb3, 0xfe, 0x29, 0x64, 0x38, 0x75, 0xa2, 0xef, 0x41, 0x0c, 0xdb, 0x96,
    0x42, 0x0f, 0xd8, 0x95, 0x3b, 0x76, 0xa1, 0xec, 0xb0, 0xfd, 0x2a, 0x67, 0xc9, 0x84, 0x53, 0x1e,
    0xeb, 0xa6, 0x71, 0x3c, 0x92, 0xdf, 0x08, 0x45, 0x19, 0x54, 0x83, 0xce, 0x60, 0x2d, 0xfa, 0xb7,
    0x5d, 0x10, 0xc7, 0x8a, 0x24, 0x69, 0xbe, 0xf3, 0xaf, 0xe2, 0x35, 0x78, 0xd6, 0x9b, 0x4c, 0x01,
    0xf4, 0xb9, 0x6e, 0x23, 0x8d, 0xc0, 0x17, 0x5a, 0x06, 0x4b, 0x9c, 0xd1, 0x7f, 0x32, 0xe5, 0xa8,
]


def crc8(data):
    c = 0
    for b in data:
        c = CRC_TABLE[(c ^ b) & 0xff]
    return c


def parse_packet(p):
    """47 바이트 패킷 -> (speed deg/s, [(angle_deg, dist_mm, intensity) x 12]). CRC 실패면 None."""
    if crc8(p[:46]) != p[46]:
        return None
    speed, start = struct.unpack_from('<HH', p, 2)
    end = struct.unpack_from('<H', p, 42)[0]
    start, end = start / 100.0, end / 100.0
    span = (end - start) % 360.0                              # 0도를 지나가는 패킷 처리
    step = span / (POINTS_PER_PKT - 1)
    pts = []
    for k in range(POINTS_PER_PKT):
        d, it = struct.unpack_from('<HB', p, 6 + 3 * k)
        pts.append(((start + step * k) % 360.0, d, it))
    return speed, pts


class LdLidar(Node):

    def __init__(self, name='ld_lidar'):
        super().__init__(name)
        p = self.declare_parameter
        self.port = p('port', '/dev/dd_lidar').value
        self.baud = p('baud', 230400).value
        self.frame_id = p('frame_id', 'laser_link').value
        self.topic = p('topic', 'scan').value
        self.range_min = p('range_min', 0.03).value              # m
        self.range_max = p('range_max', 12.0).value              # m
        self.min_intensity = p('min_intensity', 0).value         # 이보다 약한 반사는 버림 (노이즈 제거)
        self.reverse = p('reverse', True).value                  # 라이다 시계방향 -> ROS 반시계방향
        self.angle_offset = math.radians(p('angle_offset_deg', 0.0).value)  # 라이다 0도가 로봇 앞이 아니면
        res = math.radians(p('angle_resolution_deg', 0.5).value)
        self.n_bins = int(round(2 * math.pi / res))
        self.angle_inc = 2 * math.pi / self.n_bins

        if serial is None:
            raise RuntimeError('pyserial 이 없습니다: sudo apt install python3-serial')
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0, exclusive=True)   # 두 번 켜지면 실패시킨다
        except serial.SerialException as e:
            raise RuntimeError(f'{self.port} 를 열지 못했습니다: {e}\n'
                               '  - ls -l /dev/serial/by-id/  로 장치 확인\n'
                               '  - udev 규칙: dd_base/README.md 참고') from e
        self.pub = self.create_publisher(LaserScan, self.topic, 10)
        self.buf = b''
        self.ranges = None
        self.intens = None
        self.last_angle = None
        self.scan_start = None
        self.last_pub = None
        self.speed = 0
        self.crc_errors = 0
        self.reset_scan()
        self.create_timer(0.005, self.read_serial)
        self.create_timer(5.0, self.report)
        self.get_logger().info(f'{self.port}@{self.baud} -> /{self.topic} ({self.frame_id}), '
                               f'{self.n_bins} bins')

    def reset_scan(self):
        self.ranges = [math.inf] * self.n_bins
        self.intens = [0.0] * self.n_bins
        self.scan_start = self.get_clock().now()

    def report(self):
        if self.speed == 0:
            self.get_logger().warn('라이다 데이터가 없습니다 (전원 / 포트 / 보레이트 확인)')
        else:
            self.get_logger().info(f'회전 {self.speed / 360.0:.1f} Hz, CRC 오류 {self.crc_errors}',
                                   throttle_duration_sec=60.0)

    def read_serial(self):
        try:
            n = self.ser.in_waiting
            if n:
                self.buf += self.ser.read(n)
        except serial.SerialException as e:
            self.get_logger().error(f'시리얼 읽기 실패: {e}', throttle_duration_sec=2.0)
            return
        while True:
            i = self.buf.find(HEADER)
            if i < 0:
                self.buf = self.buf[-1:]
                return
            if len(self.buf) - i < PKT_LEN:
                self.buf = self.buf[i:]
                return
            pkt = self.buf[i:i + PKT_LEN]
            res = parse_packet(pkt)
            if res is None:                                     # 우연히 0x54 0x2C 가 나온 경우 -> 한 바이트 넘김
                self.crc_errors += 1
                self.buf = self.buf[i + 1:]
                continue
            self.buf = self.buf[i + PKT_LEN:]
            self.speed, pts = res
            for ang, dist, inten in pts:
                if self.last_angle is not None and ang < self.last_angle - 180.0:
                    self.publish_scan()                         # 360 -> 0 으로 넘어감 = 한 바퀴 끝
                self.last_angle = ang
                self.add_point(ang, dist, inten)

    def add_point(self, ang_deg, dist_mm, inten):
        r = dist_mm / 1000.0
        if r < self.range_min or r > self.range_max or inten < self.min_intensity:
            return
        a = math.radians(ang_deg)
        if self.reverse:
            a = -a
        a = math.atan2(math.sin(a + self.angle_offset), math.cos(a + self.angle_offset))   # -pi ~ pi
        b = int((a + math.pi) / self.angle_inc) % self.n_bins
        if r < self.ranges[b]:
            self.ranges[b] = r
            self.intens[b] = float(inten)

    def publish_scan(self):
        now = self.get_clock().now()
        scan_time = (now - self.scan_start).nanoseconds * 1e-9
        msg = LaserScan()
        # 점마다 시간을 따로 주지 않으므로 (time_increment=0) 한 바퀴의 가운데 시각을 쓴다
        mid_ns = (self.scan_start.nanoseconds + now.nanoseconds) // 2
        msg.header.stamp = Time(nanoseconds=mid_ns, clock_type=now.clock_type).to_msg()
        msg.header.frame_id = self.frame_id
        msg.angle_min = -math.pi
        msg.angle_max = -math.pi + self.angle_inc * (self.n_bins - 1)
        msg.angle_increment = self.angle_inc
        msg.time_increment = 0.0
        msg.scan_time = scan_time
        msg.range_min = self.range_min
        msg.range_max = self.range_max
        msg.ranges = self.ranges
        msg.intensities = self.intens
        if self.last_pub is not None:                           # 첫 바퀴는 중간부터라 버린다
            self.pub.publish(msg)
        self.last_pub = now
        self.reset_scan()


def main():
    rclpy.init()
    node = LdLidar()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.ser.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
