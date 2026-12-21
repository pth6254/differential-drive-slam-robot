"""실습 3: 미션 UI (Qt).

    ros2 run dd_mission mission_ui            (보통은 mission.launch.py 가 미션 노드와 함께 띄운다)

버튼 / 키
    START  (S) : /mission/start   처음 테이블부터 미션 시작
    CANCEL (C) : /mission/cancel  즉시 정지 -> IDLE
    HOME   (H) : /mission/home    진행 중 goal 취소 후 Home 으로
    창 닫기 (Q / Esc) : ROS 정리 후 종료

스레드 구조 (가이드 3.1)
    - ROS: rclpy executor 를 별도 스레드에서 spin 한다.
    - ROS 콜백은 Qt 위젯을 직접 건드리지 않는다. Qt signal 로 값만 보내고,
      Qt 가 그 signal 을 UI 스레드에서 처리한다 (다른 스레드에서 emit 하면 자동으로 queued 연결).
    - 버튼 콜백은 서비스를 직접 부르지 않고 executor.create_task() 로 ROS 스레드에 일을 넘긴다.
    - 화면은 100 ms QTimer 로 갱신한다.
    - 창을 닫으면 executor 정지 -> 노드 제거 -> rclpy.shutdown() -> 스레드 join (좀비 방지).
"""
import json
import signal
import sys
import threading
import time

import rclpy
from python_qt_binding.QtCore import QObject, Qt, QTimer, Signal
from python_qt_binding.QtGui import QFont, QKeySequence
from python_qt_binding.QtWidgets import (QApplication, QFrame, QGridLayout, QHBoxLayout, QLabel,
                                         QListWidget, QPushButton, QShortcut, QVBoxLayout, QWidget)
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

STATE_STYLE = {   # 상태 -> (표시 이름, 배경색)
    'IDLE': ('대기 (IDLE)', '#78909c'),
    'NAV_TO_STANDBY': ('테이블로 이동 중', '#1e88e5'),
    'PRECISION_PARKING': ('정밀 주차 중', '#8e24aa'),
    'UNDOCKING': ('주차 자리에서 빠져나오는 중', '#5e35b1'),
    'FAILSAFE': ('FAILSAFE: 정지', '#d84315'),
    'RETURNING_HOME': ('Home 복귀 중', '#f9a825'),
    'DONE': ('완료 (DONE)', '#43a047'),
    'ERROR': ('실패 (ERROR)', '#e53935'),
}
WORLD_NAME = {   # 미션 설정의 world -> 화면 표시
    'real': '실제 차 (record_table 로 저장한 위치)',
    'dd_outdoor': 'dd_outdoor  (실외 마을, Main St 길가 테이블)',
    'three_tables': 'three_tables  (실내, 테이블 3개가 있는 방)',
}
STALE_SEC = 1.5      # 이 시간 동안 상태가 안 오면 '연결 끊김'


class Bridge(QObject):
    """ROS 스레드 -> UI 스레드 전달용 signal."""
    state = Signal(dict)
    reply = Signal(str, bool, str)       # 명령 이름, 성공 여부, 메시지


class MissionUiNode(Node):
    def __init__(self, bridge):
        super().__init__('mission_ui')
        self.bridge = bridge
        self.create_subscription(String, 'mission/state', self.on_state, 10)
        self.srv_clients = {n: self.create_client(Trigger, f'mission/{n}') for n in ('start', 'cancel', 'home')}

    def on_state(self, msg):
        try:
            self.bridge.state.emit(json.loads(msg.data))
        except ValueError:
            pass

    def call(self, name):
        """ROS 스레드에서 실행된다 (executor.create_task 로 넘어옴)."""
        cli = self.srv_clients[name]
        if not cli.service_is_ready():
            self.bridge.reply.emit(name, False, '미션 노드 서비스가 없음 (mission_action_client 가 떠 있나?)')
            return
        sent = time.monotonic()
        fut = cli.call_async(Trigger.Request())

        def done(f):
            r = f.result()
            ms = (time.monotonic() - sent) * 1000
            if r is None:
                self.bridge.reply.emit(name, False, '응답 없음')
            else:
                self.bridge.reply.emit(name, r.success, f'{r.message}  ({ms:.0f} ms)')
        fut.add_done_callback(done)


class MissionWindow(QWidget):
    def __init__(self, node, executor, bridge):
        super().__init__()
        self.node, self.executor = node, executor
        self.last = None              # 마지막 상태 dict
        self.last_rx = 0.0            # 마지막 상태 받은 시각
        self.last_msg = None
        bridge.state.connect(self.on_state)
        bridge.reply.connect(self.on_reply)
        self.build()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(100)         # 100 ms 갱신

    # ------------------------------------------------------------------ 화면
    def build(self):
        self.setWindowTitle('dd 테이블 미션')
        self.resize(600, 680)
        big = QFont(); big.setPointSize(17); big.setBold(True)
        mid = QFont(); mid.setPointSize(12)

        self.badge = QLabel('미션 노드 연결 대기...')
        self.badge.setAlignment(Qt.AlignCenter)
        self.badge.setFont(big)
        self.badge.setMinimumHeight(56)

        grid = QGridLayout()
        self.val = {}
        rows = [('world', 'World'), ('table', '현재 테이블'), ('progress', '진행'), ('elapsed', '경과 시간'),
                ('dist', '남은 거리'), ('pose', '현재 위치 (map)'), ('parking', '주차 (간격, θ)'),
                ('parks', '주차 결과'),
                ('message', '메시지')]
        for i, (key, title) in enumerate(rows):
            t = QLabel(title); t.setFont(mid); t.setStyleSheet('color:#555')
            v = QLabel('-'); v.setFont(mid); v.setWordWrap(True)
            v.setTextInteractionFlags(Qt.TextSelectableByMouse)
            grid.addWidget(t, i, 0, Qt.AlignTop)
            grid.addWidget(v, i, 1)
            self.val[key] = v
        grid.setColumnStretch(1, 1)
        box = QFrame(); box.setFrameShape(QFrame.StyledPanel); box.setLayout(grid)

        buttons = QHBoxLayout()
        self.btn = {}
        for name, text, color in (('start', 'START  (S)', '#43a047'), ('cancel', 'CANCEL  (C)', '#e53935'),
                                  ('home', 'HOME  (H)', '#1e88e5')):
            b = QPushButton(text)
            b.setMinimumHeight(64)
            b.setFont(big)
            b.setStyleSheet(f'QPushButton {{background:{color}; color:white; border-radius:8px;}}'
                            f'QPushButton:pressed {{background:#333;}}'
                            f'QPushButton:disabled {{background:#bbb;}}')
            b.clicked.connect(lambda _=False, n=name: self.send(n))
            buttons.addWidget(b)
            self.btn[name] = b
        for key, name in (('S', 'start'), ('C', 'cancel'), ('H', 'home')):
            QShortcut(QKeySequence(key), self, activated=lambda n=name: self.send(n))
        for key in ('Q', 'Esc'):
            QShortcut(QKeySequence(key), self, activated=self.close)

        self.log = QListWidget()
        self.log.setFont(QFont('Monospace', 10))

        lay = QVBoxLayout(self)
        lay.addWidget(self.badge)
        lay.addWidget(box)
        lay.addLayout(buttons)
        lay.addWidget(QLabel('기록'))
        lay.addWidget(self.log, 1)

    def add_log(self, text):
        self.log.addItem(f'{time.strftime("%H:%M:%S")}  {text}')
        while self.log.count() > 200:
            self.log.takeItem(0)
        self.log.scrollToBottom()

    # ------------------------------------------------------------------ 버튼
    def send(self, name):
        """UI 스레드. 실제 서비스 호출은 ROS 스레드에서 하도록 넘긴다."""
        self.add_log(f'> {name.upper()} 요청')
        self.executor.create_task(self.node.call, name)

    # ------------------------------------------------------------------ signal 처리 (UI 스레드)
    def on_state(self, st):
        self.last, self.last_rx = st, time.monotonic()
        msg = st.get('message')
        if msg and msg != self.last_msg:
            self.last_msg = msg
            self.add_log(f'[{st["state"]}] {msg}')

    def on_reply(self, name, ok, message):
        self.add_log(f'< {name.upper()} {"OK" if ok else "실패"}: {message}')

    def refresh(self):
        """100 ms 마다 화면 갱신."""
        st = self.last
        alive = st is not None and time.monotonic() - self.last_rx < STALE_SEC
        if not alive:
            self.badge.setText('미션 노드 연결 안 됨' if st else '미션 노드 연결 대기...')
            self.badge.setStyleSheet('background:#424242; color:white; border-radius:8px;')
            return
        name, color = STATE_STYLE.get(st['state'], (st['state'], '#555'))
        if st['state'] == 'RETURNING_HOME' and st.get('failsafe'):
            name, color = 'FAILSAFE: Home 복귀 중', '#ef6c00'
        elif st['state'] == 'ERROR' and st.get('failsafe') and 'SAFE RETURN' in st.get('message', ''):
            name = 'SAFE RETURN COMPLETE'
        self.badge.setText(name)
        self.badge.setStyleSheet(f'background:{color}; color:white; border-radius:8px;')

        seq = st.get('sequence') or []
        world = st.get('world') or ''
        self.val['world'].setText(WORLD_NAME.get(world, world) or '-')
        self.setWindowTitle(f'dd 테이블 미션 - {world}' if world else 'dd 테이블 미션')
        self.val['table'].setText(f'Table {st["table"]}' if st.get('table') else '-')
        done = min(st.get('seq_index', 0), len(seq))
        self.val['progress'].setText(
            f'{done}/{len(seq)} 완료   (순서: Home → ' + ' → '.join(f'T{t}' for t in seq) + ' → Home)')
        self.val['elapsed'].setText(f'{st.get("elapsed", 0.0):.1f} s')
        active = st['state'] in ('NAV_TO_STANDBY', 'PRECISION_PARKING', 'UNDOCKING', 'FAILSAFE', 'RETURNING_HOME')
        d = st.get('distance_remaining')
        stall = st.get('stall')
        txt = f'{d:.2f} m' if (d is not None and active) else '-'
        if stall is not None and stall >= 3.0:
            txt += f'   (진전 없음 {stall:.0f} s)'
        self.val['dist'].setText(txt)
        p = st.get('pose')
        self.val['pose'].setText(f'({p[0]:.2f}, {p[1]:.2f})' if p else '-')
        pe = st.get('parking_error')
        if pe and pe.get('gap') is not None:
            t = f'{pe["gap"]:.3f} m,  θ = {pe["theta"]:+.1f}°'
            if pe.get('live'):
                t += f'   (주차 중: {pe.get("phase", "")}, 목표 {pe["target"]:.2f} m)'
            self.val['parking'].setText(t)
        else:
            self.val['parking'].setText('-')
        pr = st.get('park_results') or {}
        self.val['parks'].setText('   '.join(
            f'T{t} ' + (f'{g:.3f} m {th:+.1f}°' if ok else '실패') for t, (ok, g, th) in pr.items()) or '-')
        msg = st.get('message', '')
        if st.get('failed') and st.get('reason') and st['reason'] not in msg:
            msg += f'\n원인: {st["reason"]}'
        self.val['message'].setText(msg or '-')
        self.btn['start'].setEnabled(not active)

    # ------------------------------------------------------------------ 종료
    def closeEvent(self, event):
        self.timer.stop()
        event.accept()


def main(args=None):
    rclpy.init(args=args)
    app = QApplication(sys.argv[:1])
    bridge = Bridge()
    node = MissionUiNode(bridge)
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def spin():
        try:
            executor.spin()
        except (ExternalShutdownException, rclpy.executors.ShutdownException):
            pass
    ros_thread = threading.Thread(target=spin, name='ros_spin', daemon=True)
    ros_thread.start()

    win = MissionWindow(node, executor, bridge)
    win.show()

    # 터미널 Ctrl-C 로도 창을 닫는다. (Qt 이벤트 루프 안에서는 파이썬 시그널이 처리되지 않아서
    # 200 ms 마다 파이썬에 잠깐 제어를 넘겨 준다)
    signal.signal(signal.SIGINT, lambda *_: win.close())
    signal.signal(signal.SIGTERM, lambda *_: win.close())
    poke = QTimer(); poke.timeout.connect(lambda: None); poke.start(200)
    # rclpy 가 먼저 꺼지면(launch 종료 등) 창도 닫는다
    watch = QTimer(); watch.timeout.connect(lambda: None if rclpy.ok() else win.close()); watch.start(500)

    code = app.exec_()

    # 정리: executor 정지 -> 노드 제거 -> rclpy 종료 -> ROS 스레드 종료 대기
    executor.shutdown(timeout_sec=1.0)
    node.destroy_node()
    rclpy.try_shutdown()
    ros_thread.join(timeout=2.0)
    sys.exit(code)


if __name__ == '__main__':
    main()
