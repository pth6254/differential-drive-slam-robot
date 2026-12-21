"""WASD 키보드 조종 (게임 방식: 누르고 있는 동안만 움직인다).

    W : 전진        S : 후진
    A : 좌회전      D : 우회전
    Q : 전진+좌회전  E : 전진+우회전
    Shift + 키 : 빠르게 (달리기)
    Space : 즉시 정지      Ctrl-C : 종료

키를 누르지 않을 때는 아무 명령도 보내지 않는다. 그래서 자동주행(go-to-goal)과 함께 켜 두고
필요할 때만 끼어들 수 있다.

터미널은 '키를 뗐다'는 신호를 주지 않는다. 그래서 키가 눌려 있는 동안 반복해서
들어오는 입력을 보고, 일정 시간(hold_timeout) 입력이 끊기면 뗀 것으로 보고 멈춘다.
"""
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

# 키 -> (전진 방향, 회전 방향)
KEYS = {
    'w': (1.0, 0.0), 's': (-1.0, 0.0),
    'a': (0.0, 1.0), 'd': (0.0, -1.0),
    'q': (1.0, 1.0), 'e': (1.0, -1.0),
}
HELP = __doc__.split('\n\n')[1]


class WasdTeleop(Node):

    def __init__(self):
        super().__init__('wasd_teleop')
        self.declare_parameter('linear_speed', 0.5)      # m/s
        self.declare_parameter('angular_speed', 1.2)     # rad/s
        self.declare_parameter('run_scale', 2.0)         # Shift 를 누르면 곱해지는 배율
        self.declare_parameter('hold_timeout', 0.6)      # 초. 키 반복이 시작되기 전 공백보다 길게
        # true 면 /cmd_vel 을 받던 상대(시뮬레이션)가 사라졌을 때 스스로 종료한다.
        # bringup 이 띄운 조종 창이 launch 종료와 함께 닫히게 하는 용도.
        self.declare_parameter('exit_when_alone', False)
        self.exit_when_alone = self.get_parameter('exit_when_alone').value
        self.had_listener = False
        self.alone_since = None
        self.should_exit = False
        p = lambda n: self.get_parameter(n).value
        self.lin, self.ang = p('linear_speed'), p('angular_speed')
        self.run, self.hold = p('run_scale'), p('hold_timeout')
        # 실차 (최대 0.14 m/s): ros2 run dd_teleop wasd_teleop --ros-args -p real:=true
        self.declare_parameter('real', False)
        if p('real'):
            self.lin, self.ang, self.run = 0.08, 0.6, 1.7    # Shift: 0.136 m/s, 1.02 rad/s

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.cmd = Twist()
        self.last_key_time = 0.0
        self.active = False      # 지금 조종 중인가. 아닐 때는 /cmd_vel 을 보내지 않는다
        self.stop_pending = False
        self.create_timer(0.05, self.publish)            # 20 Hz

    def on_key(self, key):
        if key == ' ':
            self.cmd = Twist()
            self.last_key_time = 0.0
            self.stop_pending = True
            return
        move = KEYS.get(key.lower())
        if move is None:
            return
        scale = self.run if key.isupper() else 1.0       # Shift = 대문자
        self.cmd = Twist()
        self.cmd.linear.x = move[0] * self.lin * scale
        self.cmd.angular.z = move[1] * self.ang * scale
        self.last_key_time = time.monotonic()
        self.active = True

    def check_listener(self):
        if self.pub.get_subscription_count() > 0:
            self.had_listener, self.alone_since = True, None
        elif self.had_listener:
            self.alone_since = self.alone_since or time.monotonic()
            if time.monotonic() - self.alone_since > 3.0:
                self.should_exit = True

    def publish(self):
        if self.exit_when_alone:
            self.check_listener()
        # 키를 누르고 있는 동안만 보낸다. 떼면 정지 명령을 한 번 보내고 조용해진다.
        # (계속 0을 보내면 자동주행 노드의 명령을 덮어써서 함께 쓸 수 없다)
        if self.active and time.monotonic() - self.last_key_time > self.hold:
            self.active, self.stop_pending, self.cmd = False, True, Twist()
        if self.active:
            self.pub.publish(self.cmd)
        elif self.stop_pending:
            self.pub.publish(Twist())
            self.stop_pending = False


def main(args=None):
    rclpy.init(args=args)
    node = WasdTeleop()
    is_tty = sys.stdin.isatty()
    old = termios.tcgetattr(sys.stdin) if is_tty else None
    print(HELP)
    try:
        if is_tty:
            tty.setcbreak(sys.stdin.fileno())            # Enter 없이 한 글자씩 읽기
        while rclpy.ok() and not node.should_exit:
            if select.select([sys.stdin], [], [], 0.0)[0]:
                key = sys.stdin.read(1)
                if key in ('\x03', ''):                  # Ctrl-C 또는 입력 끝
                    break
                node.on_key(key)
            rclpy.spin_once(node, timeout_sec=0.02)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())                        # 종료할 때 반드시 정지
        if old is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
