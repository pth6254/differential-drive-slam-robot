"""실습 2~5: 시퀀스 주행 Action Client (Nav2 NavigateToPose) + 미션 명령 + Failsafe + 정밀 주차 연동.

Home -> T1 -> T2 -> T3 -> Home 처럼 정해진 순서로 테이블을 돈다.
각 테이블 방문은 세 단계다.
    Step A (Nav2)      : 주차 면 앞 standby pose 로 NavigateToPose
    Step B (정밀 주차) : /park/start (parking_controller, 실습 5)
    Step C (빠져나오기): /park/undock. 테이블에 15 cm 붙은 자리에서는 Nav2 가 출발 경로를 못 만든다.

상태 머신
    IDLE -> NAV_TO_STANDBY -> PRECISION_PARKING -> UNDOCKING -> NAV_TO_STANDBY(다음) ... -> RETURNING_HOME -> DONE
    Nav2 ABORTED       : 같은 목표를 max_retries 번 재시도, 그래도 실패하면 Home 복귀 (미션 실패)
    timeout / 주차 실패 : FAILSAFE -> (주차 중이었으면 UNDOCKING) -> RETURNING_HOME -> ERROR "SAFE RETURN COMPLETE"
    Home 복귀 실패/timeout : 정지 -> ERROR (무한 재시도 금지)

Failsafe (실습 4)
    감지 : (1) 진전 없음: progress_timeout 초 동안 '남은 거리 최소값' 이 progress_distance 만큼 줄지 않고,
               위치도 progress_move 만큼 벗어나지 않음 (바퀴 걸림, 끼임, 갇힘 등).
               경로가 없으면 Nav2 는 남은 거리를 0 으로 보내므로 0 은 무시한다. 복구 동작(후진 0.3 m) 은
               진전이 아니므로 위치 기준은 그보다 크게 잡는다.
           (2) 주차 timeout: /park/start 응답이 parking_timeout 초 안에 안 옴
           (3) 주차 실패 응답, 주차 서비스 없음
    복구 : ① 감지/로그 -> ② Nav2 goal 취소 -> ③ /cmd_vel 0 을 stop_burst 번 -> ④ 주차기 해제(/park/cancel, undock)
           -> ⑤ Home 으로 NavigateToPose -> ⑥ 도착하면 "SAFE RETURN COMPLETE"
    Home 복귀 감시: home_timeout 초 또는 진전 없음이면 정지 후 ERROR. goal 재전송도 max_goal_resends 번까지만.

명령 (실습 3, std_srvs/Trigger 서비스. UI 노드 mission_ui 또는 ros2 service call 로 부른다)
    /mission/start  : IDLE / DONE / ERROR 에서 처음 테이블부터 미션 시작
    /mission/cancel : 진행 중 goal/주차 취소 -> /cmd_vel 0 (0.5 초 동안) -> IDLE
    /mission/home   : 진행 중 goal/주차 취소 -> (주차 중이었으면 undock) -> Home
상태는 /mission/state (std_msgs/String, JSON) 로 10 Hz 발행한다.

구현 원칙
    - send_goal_async() / get_result_async() / call_async() 만 쓴다. spin 을 막는 호출 금지.
    - MultiThreadedExecutor 사용. 상태를 건드리는 곳(tick, 콜백)은 모두 하나의 lock 으로 감싼다.
    - 상태 전이는 tick()(10 Hz) 한 곳에서만 한다. 콜백은 결과를 기록만 한다.
    - 서비스 future 는 tick 에서 done() 으로 확인한다 (콜백 없음).
"""
import json
import math
import signal
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from dd_interfaces.srv import Park
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from std_srvs.srv import Trigger

# 상태
IDLE = 'IDLE'
NAV_TO_STANDBY = 'NAV_TO_STANDBY'
PRECISION_PARKING = 'PRECISION_PARKING'
UNDOCKING = 'UNDOCKING'
FAILSAFE = 'FAILSAFE'
RETURNING_HOME = 'RETURNING_HOME'
DONE = 'DONE'
ERROR = 'ERROR'
ACTIVE = (NAV_TO_STANDBY, PRECISION_PARKING, UNDOCKING, FAILSAFE, RETURNING_HOME)

NO_RESPONSE = -1     # goal 응답이 max_goal_resends 번 다 안 옴
STATUS_NAME = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
               GoalStatus.STATUS_CANCELED: 'CANCELED', NO_RESPONSE: 'NO_RESPONSE'}


def yaw_to_quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class MissionActionClient(Node):

    def __init__(self):
        super().__init__('mission_action_client')
        # ---------------- 파라미터 ----------------
        P = self.declare_parameter
        P('world', '')              # 이 설정이 맞춰진 world 이름 (UI 표시용)
        P('autostart', False)       # true: 노드가 뜨면 바로 시작 (UI 없이 시험할 때)
        P('exit_when_done', False)  # true: DONE/ERROR 가 되면 노드 종료
        P('stop_duration', 0.5)     # CANCEL 뒤 /cmd_vel 0 을 보내는 시간 [s]
        P('sequence', [1, 2, 3])
        P('home_pose', [0.0, 0.0, 0.0])
        P('table_half_depth', 0.3)
        P('standby_offset', 0.45)
        P('max_retries', 1)
        P('server_wait_timeout', 30.0)
        P('goal_response_timeout', 5.0)
        P('max_goal_resends', 3)    # goal 응답이 안 와서 다시 보내는 최대 횟수
        P('parking_mode', 'service')  # service: /park/start 호출 (실습 5) / skip: 주차 생략
        P('parking_settle', 1.0)    # skip 모드에서 standby 에 머무는 시간 [s]
        # 실습 4 failsafe
        P('progress_timeout', 10.0)   # 이 시간 동안 진전이 없으면 stall [s]
        P('progress_distance', 0.05)  # 남은 거리 최소값이 이만큼 줄면 '진전' [m]
        P('progress_move', 0.5)       # 기준 위치에서 이만큼 벗어나도 '진전' (우회 경로) [m]
        P('parking_timeout', 40.0)    # /park/start 응답 제한 [s]
        P('undock_timeout', 20.0)     # /park/undock 응답 제한 [s]
        P('home_timeout', 90.0)       # Home 복귀 전체 제한 [s]
        P('stop_burst', 5)            # failsafe 때 /cmd_vel 0 을 보내는 횟수 (10 Hz)
        p = lambda n: self.get_parameter(n).value

        self.world = p('world')
        self.sequence = [int(t) for t in p('sequence')]
        hx, hy, hyaw = p('home_pose')
        self.home = (hx, hy, math.radians(hyaw))
        self.standby = {}                     # 테이블 번호 -> (x, y, yaw)
        for t in sorted(set(self.sequence)):
            P(f'table_{t}', [0.0, 0.0, 0.0])
            cx, cy, yaw_deg = self.get_parameter(f'table_{t}').value
            yaw = math.radians(yaw_deg)
            d = p('table_half_depth') + p('standby_offset')
            self.standby[t] = (cx - d * math.cos(yaw), cy - d * math.sin(yaw), yaw)
            self.get_logger().info(
                f'Table {t}: 중심 ({cx:.2f}, {cy:.2f}) 접근 {yaw_deg:.0f}° -> '
                f'standby ({self.standby[t][0]:.2f}, {self.standby[t][1]:.2f})')
        self.max_retries = int(p('max_retries'))
        self.server_wait_timeout = float(p('server_wait_timeout'))
        self.goal_response_timeout = float(p('goal_response_timeout'))
        self.max_goal_resends = int(p('max_goal_resends'))
        self.parking_mode = p('parking_mode')
        self.parking_settle = float(p('parking_settle'))
        self.exit_when_done = bool(p('exit_when_done'))
        self.stop_duration = float(p('stop_duration'))
        self.progress_timeout = float(p('progress_timeout'))
        self.progress_distance = float(p('progress_distance'))
        self.progress_move = float(p('progress_move'))
        self.parking_timeout = float(p('parking_timeout'))
        self.undock_timeout = float(p('undock_timeout'))
        self.home_timeout = float(p('home_timeout'))
        self.stop_burst_n = int(p('stop_burst'))

        # ---------------- ROS 연결 ----------------
        self.lock = threading.RLock()
        self.cbg = MutuallyExclusiveCallbackGroup()
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=self.cbg)
        self.state_pub = self.create_publisher(String, 'mission/state', 10)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        for name, cb in (('start', self.srv_start), ('cancel', self.srv_cancel), ('home', self.srv_home)):
            self.create_service(Trigger, f'mission/{name}', cb, callback_group=self.cbg)
        # 정밀 주차기 (실습 5)
        self.park_cli = self.create_client(Park, 'park/start', callback_group=self.cbg)
        self.undock_cli = self.create_client(Trigger, 'park/undock', callback_group=self.cbg)
        self.park_cancel_cli = self.create_client(Trigger, 'park/cancel', callback_group=self.cbg)
        self.create_subscription(String, 'park/status', self.on_park_status, 10, callback_group=self.cbg)

        # ---------------- 상태 ----------------
        self.state = IDLE
        self.seq_index = 0
        self.retries = 0
        self.resends = 0
        self.mission_failed = False        # 테이블을 끝내지 못하고 Home 으로 가는 중인가
        self.failsafe = False              # failsafe 로 Home 복귀 중인가
        self.fail_reason = ''
        self.state_since = time.monotonic()
        self.mission_start = None
        self.mission_end = None            # 끝난 시각 (경과 시간을 멈춰 보이게)
        self.message = '대기 중'           # UI 에 보여 줄 마지막 사건
        self.stop_until = 0.0              # 이 시각까지 /cmd_vel 0 을 계속 보낸다 (CANCEL)
        self.stop_burst = 0                # 남은 '/cmd_vel 0' 횟수 (failsafe)
        self.user_home = False             # 사용자가 HOME 을 눌러 복귀 중인가
        self.parking_error = None          # {'gap', 'target', 'theta', 'live'}
        self.park_results = {}             # 테이블 -> (성공, 간격, 각도)
        self.op = None                     # 진행 중인 주차기 호출 {'kind', 'fut', 'since', 'sent', 'then'}
        self.fs_then_undock = False
        # 진행 중인 Nav2 goal
        self.goal_token = 0                # goal 을 보낼 때마다 +1. 지난 goal 의 늦은 콜백은 무시
        self.goal_handle = None
        self.goal_sent_at = None
        self.goal_target = None            # (이름, x, y, yaw)
        self.nav_result = None             # 콜백이 넣고 tick 이 꺼내 쓴다: GoalStatus 값
        self.feedback = None               # (x, y, distance_remaining, recoveries)
        self.last_fb_log = 0.0
        self.server_wait_start = None
        self.prog_anchor = None            # 진전 감시 기준 (x, y, 남은거리)
        self.prog_t = None                 # 마지막으로 진전이 있었던 시각

        self.create_timer(0.1, self.tick, callback_group=self.cbg)
        self.start_requested = bool(p('autostart'))
        self.get_logger().info(
            f'미션 준비: Home -> {" -> ".join(f"T{t}" for t in self.sequence)} -> Home '
            f'(parking_mode={self.parking_mode}, autostart={self.start_requested}, '
            f'stall {self.progress_timeout:.0f} s / 주차 {self.parking_timeout:.0f} s / Home {self.home_timeout:.0f} s)')

    # ================================================================ 상태 전이
    def set_state(self, new, why=''):
        if why:
            self.message = why
        if new == self.state:
            return
        self.get_logger().info(f'[상태] {self.state} -> {new}' + (f'  ({why})' if why else ''))
        self.state = new
        self.state_since = time.monotonic()
        self.publish_state()

    def publish_state(self):
        table = self.current_table()
        fb = self.feedback
        if self.mission_start is None:
            elapsed = 0.0
        else:
            elapsed = (self.mission_end or time.monotonic()) - self.mission_start
        msg = {
            'state': self.state,
            'world': self.world,
            'table': table,
            'seq_index': self.seq_index,
            'sequence': self.sequence,
            'elapsed': round(elapsed, 1),
            'distance_remaining': round(fb[2], 2) if fb else None,
            'pose': [round(fb[0], 2), round(fb[1], 2)] if fb else None,
            'failed': self.mission_failed,
            'failsafe': self.failsafe,
            'reason': self.fail_reason,
            'message': self.message,
            'parking_error': self.parking_error,
            'park_results': {str(k): v for k, v in self.park_results.items()},
            'stall': (round(time.monotonic() - self.prog_t, 1)
                      if self.prog_t is not None and self.state in (NAV_TO_STANDBY, RETURNING_HOME) else None),
        }
        self.state_pub.publish(String(data=json.dumps(msg, ensure_ascii=False)))

    def current_table(self):
        if self.state in (NAV_TO_STANDBY, PRECISION_PARKING, UNDOCKING) and self.seq_index < len(self.sequence):
            return self.sequence[self.seq_index]
        return None

    # ================================================================ 10 Hz 루프
    def tick(self):
        with self.lock:
            self._tick()

    def _tick(self):
        now = time.monotonic()
        if now < self.stop_until or self.stop_burst > 0:   # CANCEL / failsafe: 확실히 멈춘다
            self.cmd_pub.publish(Twist())
            self.stop_burst = max(0, self.stop_burst - 1)

        if self.state == IDLE:
            if self.start_requested:
                self.start_requested = False
                self.start_mission()

        elif self.state in (NAV_TO_STANDBY, RETURNING_HOME):
            self.check_goal_response(now)
            if self.state not in (NAV_TO_STANDBY, RETURNING_HOME):
                pass                                        # check_goal_response 가 상태를 바꿈
            elif self.nav_result is not None:
                status, self.nav_result = self.nav_result, None
                self.on_nav_done(status)
            else:
                self.watch_progress(now)
                if self.feedback and now - self.last_fb_log > 2.0 and self.state in (NAV_TO_STANDBY, RETURNING_HOME):
                    self.last_fb_log = now
                    x, y, dist, rec = self.feedback
                    self.get_logger().info(
                        f'  [{self.goal_target[0]}] 남은 거리 {dist:.2f} m, 현재 ({x:.2f}, {y:.2f})'
                        + (f', 복구 동작 {rec}회' if rec else ''))

        elif self.state == PRECISION_PARKING:
            if self.parking_mode == 'skip':
                if now - self.state_since >= self.parking_settle:
                    self.get_logger().info(f'Table {self.current_table()} 주차 생략 (skip 모드)')
                    self.seq_index += 1
                    self.next_table_or_home()
            else:
                self.step_op(now)

        elif self.state == UNDOCKING:
            self.step_op(now)

        elif self.state == FAILSAFE:
            # ③ /cmd_vel 0 을 다 보낸 뒤 ④ 주차기 해제 -> ⑤ Home
            if self.stop_burst == 0:
                if self.fs_then_undock:
                    self.start_op('undock', then='home')
                else:
                    self.go_home(f'FAILSAFE: Home 복귀 ({self.fail_reason})')

        self.publish_state()              # 10 Hz (UI 가 100 ms 마다 갱신)

    # ================================================================ 미션 흐름
    def start_mission(self):
        self.seq_index = 0
        self.mission_failed = False
        self.failsafe = False
        self.fail_reason = ''
        self.user_home = False
        self.parking_error = None
        self.park_results = {}
        self.mission_start = time.monotonic()
        self.mission_end = None
        self.get_logger().info('===== 미션 시작 =====')
        self.next_table_or_home()

    def next_table_or_home(self):
        if self.seq_index < len(self.sequence):
            t = self.sequence[self.seq_index]
            self.retries = 0
            self.resends = 0
            self.set_state(NAV_TO_STANDBY, f'Table {t} standby 로 이동 ({self.seq_index + 1}/{len(self.sequence)})')
            self.send_goal(f'T{t} standby', *self.standby[t])
        else:
            self.go_home('모든 테이블 완료')

    def go_home(self, why):
        self.retries = 0
        self.resends = 0
        self.set_state(RETURNING_HOME, why)
        self.send_goal('Home', *self.home)

    def on_nav_done(self, status):
        name = STATUS_NAME.get(status, f'status={status}')
        target = self.goal_target[0]
        self.goal_handle = None
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f'Nav2 결과 [{target}]: SUCCEEDED')
            if self.state == NAV_TO_STANDBY:
                t = self.current_table()
                self.feedback = None
                self.set_state(PRECISION_PARKING, f'Table {t} standby 도착 -> 정밀 주차')
                if self.parking_mode != 'skip':
                    self.start_op('park')
            else:
                self.finish()
            return

        # ABORTED / CANCELED / 응답 없음 -> 재시도 또는 포기
        self.get_logger().warn(f'Nav2 결과 [{target}]: {name}')
        if status != GoalStatus.STATUS_CANCELED and self.retries < self.max_retries:
            self.retries += 1
            self.resends = 0
            self.get_logger().warn(f'  같은 목표 재시도 ({self.retries}/{self.max_retries})')
            self.send_goal(*self.goal_target)
            return
        if self.state == NAV_TO_STANDBY:
            self.mission_failed = True
            self.fail_reason = f'Table {self.current_table()} 이동 실패 ({name})'
            self.go_home(self.fail_reason + ' -> 미션 중단, Home 복귀')
        else:
            self.home_failed(f'Home 복귀 실패 ({name})')

    def home_failed(self, why):
        """Home 으로도 못 가면 정지하고 ERROR. 더 재시도하지 않는다."""
        self.abort_goal()
        self.cancel_op()
        self.stop_burst = self.stop_burst_n
        self.fail_reason = (self.fail_reason + ' / ' if self.fail_reason else '') + why
        self.mission_end = time.monotonic()
        self.set_state(ERROR, f'{why} -> 정지. 사람이 확인해야 함')
        self.report()

    def finish(self):
        self.mission_end = time.monotonic()
        if self.user_home:
            self.set_state(DONE, f'사용자 요청으로 Home 복귀 완료 (완료한 테이블 {self.seq_index}/{len(self.sequence)})')
        elif self.failsafe:
            self.get_logger().warn(f'SAFE RETURN COMPLETE (원인: {self.fail_reason})')
            self.set_state(ERROR, f'SAFE RETURN COMPLETE  (원인: {self.fail_reason})')
        elif self.mission_failed:
            self.set_state(ERROR, f'Home 도착, 하지만 미션 실패: {self.fail_reason}')
        else:
            self.set_state(DONE, 'Home 도착 - 미션 완료')
        self.report()

    def report(self):
        el = time.monotonic() - self.mission_start if self.mission_start else 0.0
        parks = ', '.join(f'T{t} {"OK" if ok else "실패"} {g:.3f} m {th:+.1f}°'
                          for t, (ok, g, th) in self.park_results.items())
        self.get_logger().info(
            f'===== 미션 종료: {self.state}  완료한 테이블 {self.seq_index}/{len(self.sequence)}, '
            f'걸린 시간 {el:.1f} s' + (f', 주차 [{parks}]' if parks else '')
            + (f', 원인: {self.fail_reason}' if self.fail_reason else '') + ' =====')

    # ================================================================ 실습 4: failsafe
    def watch_progress(self, now):
        """Nav2 가 goal 을 받았는데 progress_timeout 동안 진전이 없으면 stall."""
        if not self.goal_handle:
            self.prog_t = None                              # 아직 수락 전: 감시하지 않음
            return
        fb = self.feedback
        if self.prog_t is None:
            self.prog_t, self.prog_anchor = now, None
        if fb is not None:
            x, y, dist = fb[0], fb[1], fb[2]
            a = self.prog_anchor                            # (기준 x, 기준 y, 지금까지 최소 남은 거리)
            if a is None:
                self.prog_anchor = (x, y, dist if dist > 0.0 else float('inf'))
            else:
                better = dist > 0.0 and a[2] - dist >= self.progress_distance
                moved = math.hypot(x - a[0], y - a[1]) >= self.progress_move
                if better or moved:
                    best = min(a[2], dist) if dist > 0.0 else a[2]
                    self.prog_anchor, self.prog_t = (x, y, best), now
        if now - self.prog_t > self.progress_timeout:
            why = f'{self.progress_timeout:.0f} s 동안 진전 없음 (stall) [{self.goal_target[0]}]'
            if self.state == RETURNING_HOME:
                self.home_failed('Home 복귀 중 ' + why)
            else:
                self.trigger_failsafe(why)
            return
        if self.state == RETURNING_HOME and now - self.state_since > self.home_timeout:
            self.home_failed(f'Home 복귀 timeout ({self.home_timeout:.0f} s)')

    def trigger_failsafe(self, why):
        """① 감지 -> ② goal 취소 -> ③ /cmd_vel 0 x stop_burst -> ④ 주차기 해제 -> ⑤ Home -> ⑥ SAFE RETURN."""
        was = self.state
        self.get_logger().error(f'!!! FAILSAFE: {why} ({was} 중)')
        self.abort_goal()                                   # ②
        parking = was in (PRECISION_PARKING, UNDOCKING) and self.parking_mode != 'skip'
        self.cancel_op()                                    # ④ (/park/cancel)
        self.stop_burst = self.stop_burst_n                 # ③ (tick 에서 10 Hz 로)
        self.cmd_pub.publish(Twist())
        self.mission_failed = True
        self.failsafe = True
        self.fail_reason = why
        self.fs_then_undock = parking and was == PRECISION_PARKING   # undock 이 실패한 거면 다시 안 함
        self.set_state(FAILSAFE, f'FAILSAFE: {why}')

    # ================================================================ 실습 5: 정밀 주차기 호출
    def start_op(self, kind, then='next'):
        """kind: park | undock. then: undock 뒤 'next'(다음 테이블) 또는 'home'."""
        self.op = {'kind': kind, 'fut': None, 'since': time.monotonic(), 'sent': None, 'then': then}
        if kind == 'undock':
            self.set_state(UNDOCKING, '주차 자리에서 빠져나오는 중' + (' (Home 복귀 전)' if then == 'home' else ''))

    def step_op(self, now):
        op = self.op
        if op is None:
            return
        kind = op['kind']
        cli = self.park_cli if kind == 'park' else self.undock_cli
        limit = self.parking_timeout if kind == 'park' else self.undock_timeout
        if op['fut'] is None:                               # 서비스 기다리는 중
            if cli.service_is_ready():
                req = Park.Request(table_id=int(self.current_table() or 0)) if kind == 'park' else Trigger.Request()
                op['fut'], op['sent'] = cli.call_async(req), now
                self.get_logger().info(f'/park/{"start" if kind == "park" else "undock"} 호출')
            elif now - op['since'] > 10.0:
                self.op_failed(kind, f'{cli.srv_name} 서비스 없음 (parking_controller 가 떠 있나?)')
            return
        if op['fut'].done():
            r = op['fut'].result()
            self.op = None
            if kind == 'park':
                self.on_park_done(r)
            else:
                self.on_undock_done(r, op['then'])
        elif now - op['sent'] > limit:
            self.op_failed(kind, f'{"주차" if kind == "park" else "undock"} timeout ({limit:.0f} s)')

    def op_failed(self, kind, why):
        if kind == 'park':
            self.park_results[self.current_table()] = (False, float('nan'), float('nan'))
        if kind == 'undock' and self.op and self.op['then'] == 'home':
            # failsafe/HOME 중 undock 실패: 더 할 것이 없으니 그래도 Home 으로 가 본다
            self.cancel_op()
            self.get_logger().warn(f'{why} -> 그대로 Home 시도')
            self.go_home(f'{why} -> Home 시도')
            return
        self.trigger_failsafe(why)

    def on_park_done(self, r):
        t = self.current_table()
        if r is None:
            return self.op_failed('park', '주차 응답 없음')
        self.parking_error = {'gap': round(r.final_distance, 3), 'target': None,
                              'theta': round(r.final_theta_deg, 1), 'live': False}
        self.park_results[t] = (bool(r.success), round(r.final_distance, 3), round(r.final_theta_deg, 1))
        if not r.success:
            return self.trigger_failsafe(f'Table {t} 주차 실패: {r.message}')
        self.get_logger().info(f'Table {t} 주차 완료: 간격 {r.final_distance:.3f} m, '
                               f'각도 {r.final_theta_deg:+.2f}°, {r.elapsed_sec:.1f} s')
        self.message = f'Table {t} 주차 완료 (간격 {r.final_distance:.3f} m, {r.final_theta_deg:+.1f}°)'
        self.start_op('undock', then='next')

    def on_undock_done(self, r, then):
        ok = r is not None and r.success
        if then == 'home':
            if not ok:
                self.get_logger().warn('undock 실패 -> 그래도 Home 시도')
            self.go_home(('FAILSAFE: ' if self.failsafe else '') + 'Home 복귀'
                         + (f' ({self.fail_reason})' if self.fail_reason else ''))
            return
        if not ok:
            return self.trigger_failsafe(f'undock 실패: {r.message if r else "응답 없음"}')
        self.seq_index += 1
        self.next_table_or_home()

    def cancel_op(self):
        """진행 중인 주차기 호출을 버리고 주차기에 정지를 요청한다."""
        if self.op is not None and self.park_cancel_cli.service_is_ready():
            self.park_cancel_cli.call_async(Trigger.Request())
            self.get_logger().info('/park/cancel 호출 (주차기 정지)')
        self.op = None

    def on_park_status(self, msg):
        with self.lock:
            if self.state != PRECISION_PARKING:
                return
            try:
                st = json.loads(msg.data)
            except ValueError:
                return
            if st.get('active') and st.get('gap') is not None:
                self.parking_error = {'gap': st['gap'], 'target': st.get('target_gap'),
                                      'theta': st.get('theta'), 'live': True, 'phase': st.get('phase')}

    # ================================================================ Nav2 action
    def send_goal(self, name, x, y, yaw):
        """비동기로 goal 을 보낸다. 서버가 아직 없으면 tick 에서 다시 시도한다."""
        self.goal_target = (name, x, y, yaw)
        self.goal_token += 1
        self.goal_handle = None
        self.nav_result = None
        self.feedback = None
        self.prog_t, self.prog_anchor = None, None
        if not self.nav.server_is_ready():
            if self.server_wait_start is None:
                self.server_wait_start = time.monotonic()
                self.get_logger().info('navigate_to_pose 서버 기다리는 중...')
            self.goal_sent_at = None       # check_goal_response 가 다시 보낸다
            return
        self.server_wait_start = None

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
        q = goal.pose.pose.orientation
        q.x, q.y, q.z, q.w = yaw_to_quat(yaw)
        self.get_logger().info(f'goal 전송 [{name}]: ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}°)')

        token = self.goal_token
        self.goal_sent_at = time.monotonic()
        fut = self.nav.send_goal_async(goal, feedback_callback=lambda m: self.on_feedback(m, token))
        fut.add_done_callback(lambda f: self.on_goal_response(f, token))

    def check_goal_response(self, now):
        """서버 대기, goal 응답 timeout 처리."""
        if self.goal_handle is not None:
            return
        if self.goal_sent_at is None:                       # 서버를 기다리는 중
            if self.nav.server_is_ready():
                self.send_goal(*self.goal_target)
            elif now - self.server_wait_start > self.server_wait_timeout:
                self.server_wait_start = None
                self.fail_reason = 'navigate_to_pose 서버 없음'
                self.mission_end = time.monotonic()
                self.set_state(ERROR, f'{self.server_wait_timeout:.0f} s 동안 Nav2 서버가 없음')
                self.report()
            return
        if now - self.goal_sent_at > self.goal_response_timeout:
            self.goal_token += 1                            # 늦게 오는 응답은 무시 (on_goal_response 에서 취소)
            if self.resends >= self.max_goal_resends:
                self.get_logger().warn(f'goal 응답이 {self.resends + 1}번 연속 없음 [{self.goal_target[0]}]')
                self.goal_handle = False
                self.nav_result = NO_RESPONSE
                return
            self.resends += 1
            self.get_logger().warn(
                f'goal 응답이 {self.goal_response_timeout:.0f} s 동안 없음 [{self.goal_target[0]}] '
                f'-> 다시 보냄 ({self.resends}/{self.max_goal_resends})')
            self.send_goal(*self.goal_target)

    def on_goal_response(self, future, token):
        with self.lock:
            self._on_goal_response(future, token)

    def _on_goal_response(self, future, token):
        handle = future.result()
        if token != self.goal_token:
            # timeout 뒤에 늦게 온 응답: 이미 새 goal 을 보냈으므로 이 goal 은 취소
            if handle is not None and handle.accepted:
                handle.cancel_goal_async()
            return
        if handle is None or not handle.accepted:
            self.get_logger().warn(f'goal 거절됨 [{self.goal_target[0]}]')
            self.nav_result = GoalStatus.STATUS_ABORTED
            self.goal_handle = False                        # 응답은 받았음 (timeout 검사 중지)
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(lambda f: self.on_result(f, token))

    def on_result(self, future, token):
        with self.lock:
            if token == self.goal_token:
                self.nav_result = future.result().status

    def on_feedback(self, msg, token):
        with self.lock:
            if token != self.goal_token:
                return
            fb = msg.feedback
            pos = fb.current_pose.pose.position
            self.feedback = (pos.x, pos.y, fb.distance_remaining, fb.number_of_recoveries)

    # ================================================================ 명령 (실습 3)
    def srv_start(self, req, res):
        with self.lock:
            if self.state in ACTIVE:
                res.success, res.message = False, f'이미 미션 진행 중 ({self.state})'
            else:
                self.start_mission()       # 항상 처음 테이블부터 (seq_index = 0)
                res.success, res.message = True, '미션 시작'
            self.get_logger().info(f'[명령] START -> {res.message}')
            return res

    def srv_cancel(self, req, res):
        with self.lock:
            was = self.state
            self.stop_robot()
            if was in ACTIVE:
                self.mission_end = time.monotonic()
                self.set_state(IDLE, f'사용자 CANCEL ({was} 중 정지)')
                res.message = '정지함'
            else:
                res.message = f'이미 정지 상태 ({was})'
            res.success = True
            self.get_logger().info(f'[명령] CANCEL -> {res.message}')
            return res

    def srv_home(self, req, res):
        with self.lock:
            was = self.state
            self.abort_goal()
            if self.mission_start is None:
                self.mission_start = time.monotonic()
            self.mission_end = None
            self.user_home = True
            if was in (PRECISION_PARKING, UNDOCKING) and self.parking_mode != 'skip':
                undocking = was == UNDOCKING and self.op is not None
                then_next = undocking and self.op['then'] == 'next'
                if undocking:
                    self.op['then'] = 'home'                # 빠져나오는 중이면 그대로 두고 끝나면 Home
                else:
                    self.cancel_op()
                    self.start_op('undock', then='home')
                res.message = 'undock 후 Home 으로 이동' if not then_next else '빠져나온 뒤 Home 으로 이동'
            else:
                self.go_home('사용자 HOME 요청')
                res.message = 'Home 으로 이동'
            res.success = True
            self.get_logger().info(f'[명령] HOME -> {res.message}')
            return res

    def abort_goal(self):
        """진행 중인 Nav2 goal 을 취소하고, 그 goal 의 늦은 결과/피드백은 무시하게 한다."""
        if self.goal_handle:
            self.goal_handle.cancel_goal_async()
        self.goal_token += 1
        self.goal_handle = None
        self.goal_sent_at = None
        self.server_wait_start = None
        self.nav_result = None
        self.feedback = None
        self.prog_t = None

    def stop_robot(self):
        """goal/주차 취소 + /cmd_vel 0. stop_duration 동안 tick 에서 0 을 계속 보낸다."""
        self.abort_goal()
        self.cancel_op()
        self.cmd_pub.publish(Twist())
        self.stop_until = time.monotonic() + self.stop_duration

    # ================================================================ 종료
    def cancel_active_goal(self):
        """Ctrl-C 로 끌 때 로봇이 마지막 goal 을 계속 따라가지 않게 취소한다."""
        self.cancel_op()
        if self.goal_handle:
            self.get_logger().info(f'진행 중인 goal 취소 [{self.goal_target[0]}]')
            return self.goal_handle.cancel_goal_async()
        return None


def main(args=None):
    # 기본 Ctrl-C 처리기는 바로 shutdown 해서 goal 취소를 보낼 수 없다. 직접 처리한다.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    # 부모가 SIGINT 를 '무시'로 넘겨주면(백그라운드 실행 등) Ctrl-C 가 먹지 않는다. 직접 등록한다.
    signal.signal(signal.SIGINT, signal.default_int_handler)
    node = MissionActionClient()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        while rclpy.ok() and not (node.exit_when_done and node.state in (DONE, ERROR)):
            executor.spin_once(timeout_sec=0.1)
        if rclpy.ok():
            node.publish_state()
            executor.spin_once(timeout_sec=0.2)
    except (KeyboardInterrupt, ExternalShutdownException):
        with node.lock:
            fut = node.cancel_active_goal()
        end = time.monotonic() + 2.0
        while fut is not None and not fut.done() and time.monotonic() < end:
            executor.spin_once(timeout_sec=0.1)
    finally:
        # 노드를 먼저 executor 에서 빼고 없앤다 (반대 순서면 남은 action 콜백이
        # "cannot use Destroyable because destruction was requested" 경고를 낸다)
        executor.remove_node(node)
        node.nav.destroy()
        node.destroy_node()
        executor.shutdown(timeout_sec=1.0)
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
