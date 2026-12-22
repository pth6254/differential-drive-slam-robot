"""robot.launch.py 를 켜고 끄고, 지도를 저장한다 (ROS 노드 없이 프로세스만 다룬다).

출력은 터미널이 아니라 로그 파일로 보낸다. 터미널이 멈추면 launch 도 출력하다 멈춰 Ctrl-C 가 듣지 않기 때문이다.
"""
import os
import re
import shutil
import signal
import subprocess
import threading
import time

NAME_RE = re.compile(r'^[A-Za-z0-9][A-Za-z0-9_-]{0,39}$')
MODES = {'drive': '수동 조종', 'slam': '지도 만들기', 'explore': '지도 만들며 자율주행', 'nav': '저장 지도 자율주행'}
LOG = os.path.expanduser('~/.ros/dd_ui_robot.log')
MAP_FILES = ('map.pgm', 'map.yaml', 'map.pbstream')
SAVING = 'ui_saving_tmp'                # 저장이 끝날 때까지 쓰는 임시 지도 이름


class UiError(Exception):
    """화면에 그대로 보여 줄 오류."""


def maps_dir():
    if os.environ.get('DD_MAPS_DIR'):
        return os.path.expanduser(os.environ['DD_MAPS_DIR'])
    pi = os.path.expanduser('~/DD_SLAM/maps')
    return pi if os.path.isdir(pi) else os.path.expanduser('~/slam_ws/maps')


def map_folder(name, must_exist=True):
    if not isinstance(name, str) or not NAME_RE.match(name):
        raise UiError('지도 이름은 영문, 숫자, _, - 만 쓸 수 있습니다')
    d = os.path.join(maps_dir(), name)
    if must_exist and not os.path.isfile(os.path.join(d, 'map.yaml')):
        raise UiError(f'지도가 없습니다: {name}')
    return d


def list_maps():
    root = maps_dir()
    if not os.path.isdir(root):
        return []
    return [{'name': n, 'extend': os.path.isfile(os.path.join(root, n, 'map.pbstream'))}
            for n in sorted(os.listdir(root))
            if NAME_RE.match(n) and n != SAVING and os.path.isfile(os.path.join(root, n, 'map.yaml'))]


def processes():
    """{pid: (부모 pid, 명령줄 인자 목록)}. 좀비는 뺀다."""
    out = {}
    for p in os.listdir('/proc'):
        if not p.isdigit():
            continue
        try:
            with open(f'/proc/{p}/cmdline', 'rb') as f:
                args = f.read().decode(errors='replace').split('\0')[:-1]
            with open(f'/proc/{p}/stat') as f:
                state, ppid = f.read().rsplit(')', 1)[1].split()[:2]
        except (OSError, IndexError):
            continue
        if args and state != 'Z':
            out[int(p)] = (int(ppid), args)
    return out


def is_robot_launch(args):
    return 'launch' in args and 'robot.launch.py' in args and any(a.endswith('/ros2') for a in args[:2])


def is_driver(args):
    return any(re.search(r'/dd_base/(base_driver|yd_lidar|ld_lidar)$', a) for a in args[:2])


def tree(procs, roots):
    """roots 와 그 자손 pid. 자식이 먼저 오게 한다."""
    got, todo = [], list(roots)
    while todo:
        p = todo.pop()
        if p in got:
            continue
        got.append(p)
        todo += [c for c, (pp, _) in procs.items() if pp == p]
    return got[::-1]


def send(pids, sig):
    for p in pids:
        try:
            os.kill(p, sig)
        except (ProcessLookupError, PermissionError):
            pass


def wait_gone(pids, timeout):
    end = time.monotonic() + timeout
    while True:
        left = [p for p in pids if p in processes()]
        if not left or time.monotonic() > end:
            return left
        time.sleep(0.2)


class RobotProcess:
    """동시에 하나만 켠다. 켜고 끄기는 다른 스레드에서 돌고, 화면은 busy 를 보고 기다린다."""

    def __init__(self, command=None):
        self.command = command or ['ros2', 'launch', 'dd_bringup', 'robot.launch.py']
        self.proc = None
        self.mode = None
        self.map = None
        self.extend = False
        self.since = 0.0
        self.busy = ''
        self.message = ''
        self.lock = threading.Lock()

    def running(self):
        return self.proc is not None and self.proc.poll() is None

    def external(self):
        """이 화면이 켜지 않은 robot.launch.py / 드라이버의 pid."""
        procs = processes()
        mine = set(tree(procs, [self.proc.pid])) if self.running() else set()
        return [p for p, (_, a) in procs.items() if p not in mine and (is_robot_launch(a) or is_driver(a))]

    def begin(self, text):
        with self.lock:
            if self.busy:
                raise UiError(f'먼저 진행 중인 작업이 끝나야 합니다: {self.busy}')
            self.busy = text

    def run(self, text, func):
        """func 을 뒤에서 실행하고 결과 문장을 message 에 남긴다."""
        self.begin(text)

        def work():
            try:
                self.message = func()
            except UiError as e:
                self.message = f'실패: {e}'
            except Exception as e:  # noqa: BLE001
                self.message = f'실패: {type(e).__name__}: {e}'
            finally:
                self.busy = ''
        threading.Thread(target=work, daemon=True).start()

    def check(self, mode, map_name=''):
        if mode not in MODES:
            raise UiError('알 수 없는 모드입니다')
        if mode == 'nav':
            map_folder(map_name)
        if self.external():
            raise UiError('다른 창에서 켠 로봇 프로그램이 있습니다. 먼저 [모두 종료]를 누르세요')

    def start(self, mode, map_name='', pose=None, update=True):
        """pose: 지도에서 차가 있는 곳 (x, y, yaw). 없으면 지도의 시작 자리. update: 새로운 곳을 이어 그린다."""
        self.check(mode, map_name)
        if self.running():
            raise UiError('이미 켜져 있습니다. 먼저 종료하세요')
        args = {'drive': ['slam:=false'], 'slam': [], 'explore': ['nav:=true'],
                'nav': ['nav:=true', f'map:={map_name}']}[mode]
        if mode == 'nav' and pose:
            args += [f'{k}:={v:.4f}' for k, v in zip(('x', 'y', 'yaw'), pose)]
        if mode == 'nav' and not update:
            args.append('update:=false')
        extend = update and mode == 'nav' and os.path.isfile(os.path.join(map_folder(map_name), 'map.pbstream'))
        os.makedirs(os.path.dirname(LOG), exist_ok=True)
        with open(LOG, 'wb') as log:
            self.proc = subprocess.Popen(self.command + args, stdin=subprocess.DEVNULL, stdout=log,
                                         stderr=subprocess.STDOUT, start_new_session=True)
        self.mode, self.map, self.extend = mode, map_name if mode == 'nav' else None, extend
        self.since = time.monotonic()
        return ''

    def stop_now(self, include_external=False):
        """정상 종료(INT) -> TERM -> KILL. 끝날 때까지 기다린다."""
        roots = [self.proc.pid] if self.running() else []
        if include_external:
            roots += self.external()
        pids = tree(processes(), roots)
        left = pids
        if roots:
            send(roots, signal.SIGINT)
            left = wait_gone(pids, 10.0)
            for sig, sec in ((signal.SIGTERM, 4.0), (signal.SIGKILL, 2.0)):
                if left:
                    send(left, sig)
                    left = wait_gone(left, sec)
        if self.proc is not None:
            try:
                self.proc.wait(timeout=1)
            except subprocess.TimeoutExpired:
                pass
        if left:
            raise UiError(f'종료되지 않은 프로그램: {left}')
        self.proc = self.mode = self.map = None
        self.extend = False
        return '모두 종료했습니다' if roots else '켜져 있는 로봇 프로그램이 없습니다'

    def save_map(self, name, overwrite):
        """임시 이름으로 저장하고, 성공했을 때만 제자리로 옮긴다 (실패해도 이전 지도는 그대로)."""
        d = map_folder(name, must_exist=False)
        if name == SAVING:
            raise UiError('쓸 수 없는 이름입니다')
        if os.path.isfile(os.path.join(d, 'map.yaml')) and not overwrite:
            raise UiError(f'같은 이름의 지도가 있습니다: {name}')
        same_frame = self.map == name            # 이어 그린 지도면 좌표가 같으므로 구역을 그대로 쓴다
        tmp = os.path.join(maps_dir(), SAVING)
        shutil.rmtree(tmp, ignore_errors=True)
        r = subprocess.run(['ros2', 'launch', 'dd_bringup', 'save_map.launch.py', f'name:={SAVING}'],
                           stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=60)
        return self.install_map(tmp, d, same_frame, r.stdout[-300:])

    @staticmethod
    def install_map(tmp, d, same_frame, detail=''):
        new = [f for f in MAP_FILES if os.path.isfile(os.path.join(tmp, f))]
        if not {'map.pgm', 'map.yaml'} <= set(new):
            shutil.rmtree(tmp, ignore_errors=True)
            raise UiError('지도를 받지 못했습니다. 이전 지도는 그대로입니다. ' + detail)
        os.makedirs(d, exist_ok=True)
        keep = MAP_FILES if same_frame else MAP_FILES + ('zones.yaml', 'places.yaml')
        old = [f for f in (*keep, 'map_original.pgm') if os.path.isfile(os.path.join(d, f))]
        if old:
            prev = os.path.join(d, 'previous')
            shutil.rmtree(prev, ignore_errors=True)
            os.makedirs(prev)
            for f in old:
                shutil.move(os.path.join(d, f), prev)
        for f in new:
            shutil.move(os.path.join(tmp, f), d)
        shutil.rmtree(tmp, ignore_errors=True)
        note = '' if 'map.pbstream' in new else ' (이어 그리기용 상태는 저장되지 않음)'
        if {'zones.yaml', 'places.yaml'} & set(old):
            note += ' (좌표가 달라져 이전 구역과 장소는 previous 로 옮김)'
        return f'지도 저장 완료: {os.path.basename(d)}{note}'
