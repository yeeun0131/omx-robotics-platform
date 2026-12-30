#!/usr/bin/env python3
"""OMX 디지털 트윈 서버: 화면을 제공하고 실물 팔의 관절 각도를 읽어 브라우저로 보낸다."""
import argparse
import errno
import functools
import glob
import json
import os
import struct
import threading
import time
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer

from dxl import Bus
from studio_api import StudioController

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1']
# 모터 ID는 ROBOTIS 공식 설정(omx_f / omx_l ros2_control.xacro)과 같다.
ARMS = {'omx_f': range(11, 17), 'omx_l': range(1, 7)}
PRESENT_POSITION = (132, 4)
PERIOD = 0.02  # 50 Hz


def to_degrees(raw):
    """모터값 → 각도. 공식 변환(2048 = 0도, 4096 = 한 바퀴)을 -180~180도로 맞춘다."""
    value = struct.unpack('<i', raw)[0]
    return ((value - 2048) * 360 / 4096 + 180) % 360 - 180


def explain(e):
    if e.errno in (errno.EACCES, errno.EPERM):
        return '포트 권한이 없습니다. 터미널에서 sudo usermod -aG dialout $USER 실행 후 PC를 재시작하세요.'
    if e.errno == errno.EBUSY:
        return '다른 프로그램이 포트를 쓰고 있습니다. 그 프로그램을 닫아 주세요.'
    return f'포트 오류: {e.strerror or e}'


class Hub:
    """포트별 읽기 스레드를 관리하고 최신 상태를 보관한다."""

    def __init__(self, pattern, skip=None):
        self.pattern = pattern
        self.skip = skip     # ROS 드라이버가 쓰는 포트는 건드리지 않는다
        self.control = None  # 실물 조종 상태 (ROS로 실행했을 때만)
        self.pen = None      # 드로잉 컨트롤러의 펜 신호 (미션 중 True/False, 아니면 None)
        self.cond = threading.Condition()
        self.arms = {}    # 'omx_f' -> 상태
        self.ros_ts = {}  # ROS 브리지 마지막 갱신 시각 (충돌 방지)
        self.notes = {}   # 포트 -> 문제 설명
        self.seq = 0
        self.active = set()
        self.usb_paused = False
        self._buses = {}  # port -> Bus (for clean release when Docker ROS takes over)

    def pause_usb(self):
        """Release all direct USB serial ports so Docker ROS drivers can open them exclusively."""
        self.usb_paused = True
        for port, bus in list(self._buses.items()):
            try:
                bus.close()
            except Exception:
                pass
            self._buses.pop(port, None)
        with self.cond:
            self.notes.clear()
            self._changed()

    def resume_usb(self):
        self.usb_paused = False

    def start(self):
        threading.Thread(target=self._scan, daemon=True).start()

    def _changed(self):
        self.seq += 1
        self.cond.notify_all()

    def note(self, port, text):
        with self.cond:
            if self.notes.get(port) != text:
                if text:
                    self.notes[port] = text
                    print(f'[{os.path.basename(port)}] {text}', flush=True)
                else:
                    self.notes.pop(port, None)
                self._changed()

    def arm(self, name):
        with self.cond:
            state = self.arms.get(name)
            return dict(state) if state else None

    def put(self, name, deg, hz):
        with self.cond:
            self.ros_ts[name] = time.monotonic()
            self.arms[name] = {'port': None, 'deg': deg, 'hz': hz, 't': time.time()}
            self._changed()

    def drop(self, name):
        with self.cond:
            if self.arms.pop(name, None):
                self._changed()

    def set_pen(self, pen):
        pen = None if pen is None else bool(pen)
        with self.cond:
            if pen != self.pen:
                self.pen = pen
                self._changed()

    def set_control(self, status):
        with self.cond:
            self.control = status
            self._changed()

    def _scan(self):
        while True:
            if self.usb_paused:
                time.sleep(0.5)
                continue
            ports = set(glob.glob(self.pattern)) - {self.skip}
            for port in set(self.notes) - ports:
                self.note(port, None)
            for port in ports - self.active:
                self.active.add(port)
                threading.Thread(target=self._run, args=(port,), daemon=True).start()
            time.sleep(1)

    def _run(self, port):
        bus = arm = None
        try:
            bus = Bus(port)
            self._buses[port] = bus
            arm = self._serve(port, bus)
        except OSError as e:
            if not self.usb_paused and os.path.exists(port):
                self.note(port, explain(e))
        finally:
            self._buses.pop(port, None)
            if bus:
                bus.close()
            with self.cond:
                for name in [n for n, s in self.arms.items() if s['port'] == port]:
                    del self.arms[name]
                    print(f'[{name}] 연결 끊김', flush=True)
                    self._changed()
            time.sleep(2)  # 잠시 뒤 자동으로 다시 시도
            self.active.discard(port)

    def _serve(self, port, bus):
        found = {a: [i for i in ids if any(bus.ping(i) for _ in range(3))] for a, ids in ARMS.items()}
        arm = max(found, key=lambda a: len(found[a]))
        ids = found[arm]
        if not ids:
            self.note(port, '보드는 연결됐지만 모터가 응답하지 않습니다. 팔의 전원과 케이블을 확인하세요.')
            return
        missing = [i for i in ARMS[arm] if i not in ids]
        with self.cond:
            if arm in self.arms:
                duplicate = True
            else:
                duplicate = False
                self.arms[arm] = {'port': port, 'deg': {}, 'hz': 0, 't': time.time()}
        if duplicate:
            self.note(port, f'{arm} 팔이 두 개 연결돼 있어 하나만 사용합니다.')
            return
        self.note(port, f'{arm}: 응답 없는 모터 ID {missing}' if missing else None)
        print(f'[{arm}] 연결됨: {os.path.basename(port)}, 모터 ID {ids}', flush=True)

        names = dict(zip(ARMS[arm], JOINTS))
        fails, times, tick = 0, [], time.monotonic()
        while fails < 25 and not self.usb_paused:
            sent = time.time()
            data = bus.sync_read(ids, *PRESENT_POSITION)
            fails = 0 if len(data) == len(ids) else fails + 1
            if data:
                now = time.monotonic()
                times = [t for t in times if now - t < 1] + [now]
                with self.cond:
                    # ROS 2 /joint_states 브리지가 활성화된 동안에는 실물 USB 읽기가 화면을 덮어쓰지 않도록 방지
                    if now - self.ros_ts.get(arm, 0.0) >= 1.0:
                        state = self.arms.get(arm)
                        if state is None:
                            state = {'port': port, 'deg': {}, 'hz': 0, 't': sent}
                            self.arms[arm] = state
                        state['deg'] = {**state['deg'], **{names[i]: round(to_degrees(d), 2) for i, d in data.items()}}
                        state['hz'], state['t'] = len(times), sent
                        self._changed()
            tick = max(tick + PERIOD, time.monotonic())
            time.sleep(max(0, tick - time.monotonic()))
        self.note(port, f'{arm}: 모터 응답이 끊겼습니다. 전원과 케이블을 확인하세요.')

    def snapshot(self):
        arms = {n: {k: s[k] for k in ('deg', 'hz', 't')} for n, s in self.arms.items() if s['deg']}
        return json.dumps({'arms': arms, 'notes': sorted(self.notes.values()), 'control': self.control, 'pen': self.pen},
                          ensure_ascii=False)


class Handler(SimpleHTTPRequestHandler):
    hub = None
    ros = None
    studio = None
    viewers = 0
    viewers_lock = threading.Lock()

    def _send_json(self, code, payload):
        data = json.dumps(payload, ensure_ascii=False).encode('utf-8')
        self.send_response(code)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_POST(self):
        # 다른 웹사이트가 팔을 움직이지 못하도록 이 화면에서 보낸 요청만 받는다.
        host = (self.headers.get('Host') or '').rsplit(':', 1)[0]
        if host not in ('localhost', '127.0.0.1') or self.headers.get('X-OMX-Twin') != '1':
            return self.send_error(403)
        raw_len = min(int(self.headers.get('Content-Length', 0)), 200_000)
        try:
            body = json.loads(self.rfile.read(raw_len) or b'{}')
        except ValueError:
            return self.send_error(400)

        if self.path == '/control':
            if not self.ros:
                return self.send_error(403)
            try:
                self.ros.control(body.get('action'), body.get('speed'))
            except (ValueError, AttributeError):
                return self.send_error(400)
            self.send_response(204)
            self.end_headers()
            return

        if self.studio and self.path.startswith('/api/studio/'):
            route = self.path[len('/api/studio/'):]
            if route == 'docker_start':
                ok, msg = self.studio.handle_docker_start(body)
                return self._send_json(200 if ok else 400, {'ok': ok, 'message': msg})
            if route == 'terminal':
                ok, msg = self.studio.handle_terminal(body)
                return self._send_json(200 if ok else 400, {'ok': ok, 'message': msg})
            if route == 'draw':
                ok, msg = self.studio.handle_draw(body)
                return self._send_json(200 if ok else 400, {'ok': ok, 'message': msg})
            if route == 'trail':
                ok, msg = self.studio.handle_trail(body)
                return self._send_json(200 if ok else 400, {'ok': ok, 'message': msg})
            if route == 'quick_action':
                ok, msg = self.studio.handle_quick_action(body)
                return self._send_json(200 if ok else 400, {'ok': ok, 'message': msg})
            if route == 'bridge':
                status = self.studio.set_bridge(bool(body.get('enabled', True)), body.get('container'))
                return self._send_json(200, {'ok': True, 'status': status})
            if route == 'estop':
                ok, msg = self.studio.handle_estop(body)
                return self._send_json(200 if ok else 400, {'ok': ok, 'message': msg})
            if route == 'resume':
                ok, msg = self.studio.handle_resume(body)
                return self._send_json(200 if ok else 400, {'ok': ok, 'message': msg})
            return self.send_error(404)

        return self.send_error(403)

    def do_GET(self):
        if self.path == '/events':
            return self._events()
        if self.studio and self.path == '/api/studio/status':
            return self._send_json(200, self.studio.get_status())
        return super().do_GET()

    def end_headers(self):
        self.send_header('Cache-Control', 'no-cache')
        super().end_headers()

    def _events(self):
        self.send_response(200)
        self.send_header('Content-Type', 'text/event-stream; charset=utf-8')
        self.end_headers()
        seen = -1
        with self.viewers_lock:
            Handler.viewers += 1
        try:
            while True:
                with self.hub.cond:
                    self.hub.cond.wait_for(lambda: self.hub.seq != seen, timeout=2)
                    seen, body = self.hub.seq, self.hub.snapshot()
                self.wfile.write(f'data: {body}\n\n'.encode())
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError):
            pass
        finally:
            with self.viewers_lock:
                Handler.viewers -= 1

    def log_message(self, *args):
        pass


def find_port(pattern, arm):
    """해당 팔이 연결된 포트를 찾아 돌려준다."""
    problems = []
    for port in sorted(glob.glob(pattern)):
        try:
            bus = Bus(port)
        except OSError as e:
            problems.append(explain(e))
            continue
        try:
            if all(any(bus.ping(i) for _ in range(3)) for i in ARMS[arm]):
                return port
        except OSError as e:
            problems.append(explain(e))
        finally:
            bus.close()
    raise SystemExit('\n'.join(sorted(set(problems))) or f'{arm}를 찾지 못했습니다. 전원과 USB 케이블을 확인하세요.')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('port', nargs='?', type=int, default=8000)
    ap.add_argument('--devices', default='/dev/serial/by-id/*OpenRB-150*', help='시리얼 포트 검색 패턴')
    ap.add_argument('--find', choices=ARMS, help='팔이 연결된 포트만 출력하고 끝낸다')
    ap.add_argument('--ros', metavar='PORT', help='ROS 2로 OMX-F를 제어한다. PORT는 드라이버가 쓰는 OMX-F 포트')
    args = ap.parse_args()
    if args.find:
        return print(find_port(args.devices, args.find))
    web = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'web')
    Handler.hub = Hub(args.devices, args.ros)
    Handler.studio = StudioController(Handler.hub, lambda: Handler.ros)
    ThreadingHTTPServer.daemon_threads = True
    try:
        httpd = ThreadingHTTPServer(('127.0.0.1', args.port), functools.partial(Handler, directory=web))
    except OSError:
        raise SystemExit(f'{args.port}번 포트를 이미 쓰고 있습니다. 전에 켠 터미널에서 Ctrl+C를 누르거나 '
                         f'bash run.sh {args.port + 1000} 으로 실행하세요.')
    Handler.hub.start()
    if args.ros:
        from ros_link import RosLink
        Handler.ros = RosLink(Handler.hub, lambda: Handler.viewers)
    else:
        # Auto-attach Docker /joint_states bridge if open_manipulator container is running
        st = Handler.studio.get_status()
        if st['containers']:
            Handler.studio.start_bridge(st['default_container'])
    print(f'브라우저에서 http://localhost:{args.port} 를 여세요. 종료: Ctrl+C', flush=True)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        Handler.studio.stop_bridge()
        print()


if __name__ == '__main__':
    main()
