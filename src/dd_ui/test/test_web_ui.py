"""웹 화면 시험: 조종 신호 끊김 정지, 화면 여러 개, PIN, 지도 저장 실패 보호, 프로세스 종료."""
import http.client
import os
import sys
import threading
import time

import numpy as np
import pytest

from dd_ui import robot_process as rp
from dd_ui.web_ui import DEADMAN, Drive, Server, blocked, make_handler, number


def test_drive_stops_when_signal_is_lost():
    d = Drive()
    assert d.output(0.0) is None                       # 조종하지 않으면 자율주행을 방해하지 않는다
    assert d.set('a', 1, 0.08, 0.0, 10.0) == 'start'
    assert d.output(10.1) == (0.08, 0.0)
    assert d.output(10.0 + DEADMAN + 0.01) == (0.0, 0.0)   # 끊기면 정지 한 번
    assert d.output(10.6) is None


def test_late_signal_after_release_is_ignored():
    d = Drive()
    d.set('a', 5, 0.08, 0.0, 10.0)
    d.set('a', 7, 0.0, 0.0, 10.1)
    assert d.set('a', 6, 0.08, 0.0, 10.15) is False    # 늦게 도착한 앞 순번
    assert d.output(10.2) == (0.0, 0.0)


def test_second_screen_cannot_interfere():
    d = Drive()
    d.set('a', 1, 0.08, 0.0, 10.0)
    with pytest.raises(rp.UiError):
        d.set('b', 1, -0.08, 0.0, 10.1)
    assert d.output(10.2) == (0.08, 0.0)
    assert d.set('b', 3, -0.08, 0.0, 11.0) == 'start'  # 놓은 뒤에는 된다


def test_stop_button_wins_over_held_key():
    d = Drive()
    d.set('a', 1, 0.08, 0.0, 10.0)
    d.stop(10.1)
    assert d.set('a', 2, 0.08, 0.0, 10.2) is False
    assert d.output(10.3) == (0.0, 0.0)
    assert d.output(11.2) == (0.0, 0.0) and d.output(11.3) is None


@pytest.mark.parametrize('bad', [None, 'x', float('nan'), float('inf'), True, 5])
def test_number_rejects_bad_values(bad):
    with pytest.raises(rp.UiError):
        number(bad, -1, 1, 'v')


@pytest.mark.parametrize('bad', ['', '../x', 'a/b', '.x', 'a b', 'x:=y', None, '-x'])
def test_bad_map_names(bad):
    with pytest.raises(rp.UiError):
        rp.map_folder(bad, must_exist=False)


def fill(d, names, text):
    os.makedirs(d, exist_ok=True)
    for n in names:
        with open(os.path.join(d, n), 'w') as f:
            f.write(text)


def read(*p):
    with open(os.path.join(*p)) as f:
        return f.read()


def test_failed_save_keeps_old_map(tmp_path):
    tmp, d = str(tmp_path / 'tmp'), str(tmp_path / 'room')
    fill(d, ['map.pgm', 'map.yaml', 'zones.yaml'], 'old')
    fill(tmp, ['map.pbstream'], 'new')
    with pytest.raises(rp.UiError):
        rp.RobotProcess.install_map(tmp, d, False)
    assert read(d, 'map.pgm') == 'old' and not os.path.exists(os.path.join(d, 'previous'))


@pytest.mark.parametrize('same', [True, False])
def test_save_backs_up_and_handles_zones(tmp_path, same):
    tmp, d = str(tmp_path / 'tmp'), str(tmp_path / 'room')
    fill(d, ['map.pgm', 'map.yaml', 'zones.yaml'], 'old')
    fill(tmp, rp.MAP_FILES, 'new')
    rp.RobotProcess.install_map(tmp, d, same)
    assert read(d, 'map.pgm') == 'new' and read(d, 'previous', 'map.pgm') == 'old'
    assert os.path.exists(os.path.join(d, 'zones.yaml')) is same


def test_stop_kills_stubborn_children(monkeypatch, tmp_path):
    monkeypatch.setattr(rp, 'LOG', str(tmp_path / 'log'))
    real = rp.wait_gone
    monkeypatch.setattr(rp, 'wait_gone', lambda p, t: real(p, 0.8))
    monkeypatch.setattr(rp.RobotProcess, 'external', lambda self: [])
    code = ("import signal,subprocess,sys,time;"
            "signal.signal(signal.SIGINT,signal.SIG_IGN);signal.signal(signal.SIGTERM,signal.SIG_IGN);"
            "p=subprocess.Popen([sys.executable,'-c','import signal,time;signal.signal(2,signal.SIG_IGN);"
            "signal.signal(15,signal.SIG_IGN);time.sleep(60)']);time.sleep(60)")
    r = rp.RobotProcess([sys.executable, '-c', code])
    r.start('drive')
    time.sleep(1.0)
    with pytest.raises(rp.UiError):
        r.start('drive')                               # 두 번 켜지지 않는다
    pids = rp.tree(rp.processes(), [r.proc.pid])
    assert len(pids) == 2
    r.stop_now()
    assert not [p for p in pids if p in rp.processes()] and not r.running()


def test_launch_detection():
    ros2 = ['/usr/bin/python3', '/opt/ros/jazzy/bin/ros2', 'launch', 'dd_bringup', 'robot.launch.py']
    assert rp.is_robot_launch(ros2) and not rp.is_robot_launch(['vim', 'robot.launch.py'])
    assert rp.is_driver(['/usr/bin/python3', '/x/lib/dd_base/base_driver']) and not rp.is_driver(['cat', 'base_driver'])


def test_blocked_goal_uses_map_axes():
    a = np.zeros((40, 60), np.int8)
    a[30, 10] = 100                                    # x = -1 + 0.5, y = -1 + 1.5
    assert blocked(a, 0.05, -1.0, -1.0, -0.47, 0.53)
    assert blocked(a, 0.05, -1.0, -1.0, -0.40, 0.53)   # 0.1 m 안
    assert not blocked(a, 0.05, -1.0, -1.0, -0.2, 0.53)
    assert not blocked(a, 0.05, -1.0, -1.0, 0.53, -0.47) and not blocked(a, 0.05, -1.0, -1.0, 99, 99)


class FakeApp:
    def __init__(self):
        self.calls = []

    def get(self, path, name):
        return b'{}', 'application/json', {}

    def post(self, path, body):
        self.calls.append(path)
        return {'ok': True}


def test_pin_is_required_and_locks_out(tmp_path):
    page = tmp_path / 'i.html'
    page.write_text('hi')
    app = FakeApp()
    srv = Server(('127.0.0.1', 0), make_handler(app, '123456', str(page)))
    threading.Thread(target=srv.serve_forever, daemon=True).start()

    def ask(method, path, pin=None, body=None, src='127.0.0.1'):
        c = http.client.HTTPConnection('127.0.0.1', srv.server_port, timeout=5, source_address=(src, 0))
        c.request(method, path, body, {'X-DD-Pin': pin} if pin else {})
        r = c.getresponse()
        r.read()
        c.close()
        return r.status
    try:
        assert ask('GET', '/') == 200
        assert ask('POST', '/api/drive', None, '{}') == 401 and app.calls == []
        assert ask('POST', '/api/drive', '123456', '{}') == 200 and app.calls == ['/api/drive']
        assert ask('POST', '/api/drive', '123456', '[1]') == 400
        assert ask('GET', '/../../etc/passwd', '123456') == 404
        assert [ask('GET', '/api/state', '000000') for _ in range(5)] == [401] * 5
        assert ask('GET', '/api/state', '123456') == 401      # 5번 틀리면 잠시 잠긴다
        assert ask('POST', '/api/stop', '123456', '{}', '127.0.0.2') == 200   # 다른 기기의 정지는 된다
    finally:
        srv.shutdown()
