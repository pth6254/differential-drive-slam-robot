"""YDLIDAR G4 -> sensor_msgs/LaserScan. 스캔 조립과 발행은 ld_lidar 와 같다.

LD19 와 달리 시작 명령을 보내야 돌기 시작한다. 노드를 끄면 정지 명령을 보낸다.

명령: A5 60 시작, A5 65 정지
패킷 (little endian, 10 + 2 x LSN 바이트):
    AA 55 | CT(1, bit0 = 한 바퀴 시작) | LSN(1, 점 개수) | FSA(2) | LSA(2) | CS(2) | LSN x 거리(2)
    각도 = (FSA >> 1) / 64 deg,  거리 = 값 / 4 mm (0 = 측정 실패),  CS = 나머지 16 비트 값들의 XOR
    삼각측량 방식이라 거리에 따라 각도를 보정한다 (angle_correction)

    ros2 run dd_base yd_lidar --ros-args -p port:=/dev/dd_lidar
"""
import math
import struct
import time

import rclpy
from dd_base.ld_lidar import LdLidar, serial
from rclpy.executors import ExternalShutdownException

HEADER = b'\xaa\x55'
HEAD_LEN = 10
CMD_START = b'\xa5\x60'
CMD_STOP = b'\xa5\x65'


def angle_correction(mm):
    """거리(mm)에 따른 각도 보정값 (deg). YDLIDAR G4 프로토콜의 식."""
    return math.degrees(math.atan(21.8 * (155.3 - mm) / (155.3 * mm)))


def parse_packet(p):
    """패킷 하나 -> (한 바퀴 시작인가, [(angle_deg, dist_mm)]). 체크섬이 틀리면 None. 측정 실패한 점은 뺀다."""
    w = struct.unpack(f'<{len(p) // 2}H', p)
    check = 0
    for i, v in enumerate(w):
        if i != 4:
            check ^= v
    if check != w[4]:
        return None
    first, last = (w[2] >> 1) / 64.0, (w[3] >> 1) / 64.0
    n = len(w) - 5
    step = ((last - first) % 360.0) / (n - 1) if n > 1 else 0.0
    pts = []
    for k, s in enumerate(w[5:]):
        if s:
            mm = s / 4.0
            pts.append(((first + step * k + angle_correction(mm)) % 360.0, mm))
    return bool(p[2] & 1), pts


class YdLidar(LdLidar):

    def __init__(self):
        super().__init__('yd_lidar')
        self.turns = 0                                          # 지난 report 이후 바퀴 수
        self.start_motor()

    def start_motor(self):
        self.ser.write(CMD_STOP)
        time.sleep(0.1)
        self.ser.reset_input_buffer()
        self.buf = b''
        self.ser.write(CMD_START)

    def stop(self):
        try:
            self.ser.write(CMD_STOP)
            self.ser.flush()
        except serial.SerialException:
            pass

    def report(self):
        if self.turns == 0:
            self.get_logger().warn('라이다 데이터가 없습니다 (전원 / 포트 확인). 시작 명령을 다시 보냅니다')
            try:
                self.start_motor()
            except serial.SerialException as e:
                self.get_logger().error(f'시리얼 쓰기 실패: {e}')
        else:
            self.get_logger().info(f'회전 {self.turns / 5.0:.1f} Hz, 체크섬 오류 {self.crc_errors}',
                                   throttle_duration_sec=60.0)
        self.turns = 0

    def read_serial(self):
        try:
            n = self.ser.in_waiting
            if n:
                self.buf += self.ser.read(n)
        except (serial.SerialException, OSError) as e:
            self.get_logger().error(f'시리얼 읽기 실패: {e}', throttle_duration_sec=2.0)
            return
        while True:
            i = self.buf.find(HEADER)
            if i < 0:
                self.buf = self.buf[-1:]
                return
            self.buf = self.buf[i:]
            if len(self.buf) < HEAD_LEN:
                return
            size = HEAD_LEN + 2 * self.buf[3]
            if len(self.buf) < size:
                return
            res = parse_packet(self.buf[:size])
            if res is None:                                     # 거리 값에 우연히 AA 55 가 나온 경우 등
                self.crc_errors += 1
                self.buf = self.buf[2:]
                continue
            self.buf = self.buf[size:]
            new_turn, pts = res
            if new_turn:
                self.turns += 1
                self.publish_scan()
            for ang, mm in pts:
                self.add_point(ang, mm, 0)


def main():
    rclpy.init()
    node = YdLidar()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop()
        node.ser.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
