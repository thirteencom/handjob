"""本地网页服务。默认只看画面；--allow-motion 才开放真机入口。
运行：py -3.12 web_server.py [--demo] [--allow-motion]
仅监听 127.0.0.1，不提供远程控制/任意串口命令接口。
"""
import argparse
import base64
from concurrent.futures import Future, TimeoutError
import json
import math
from pathlib import Path
import queue
import re
import secrets
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit, unquote

from gesture_follow_3d import SEND_INTERVAL, FOLLOW_TORQUE, FOLLOW_SPEED

LO, HI = -3904, 8000
LEASE_SECONDS = 3.0
FRAME_TIMEOUT = .8


def parse_calibration(text):
    result = {}
    for line in text.splitlines():
        m = re.fullmatch(r'ID\s+(\d+)\s+saved:\s+start=(-?\d+)\s+middle=(-?\d+)\s+end=(-?\d+)', line.strip())
        if not m:
            continue
        i, start, middle, end = map(int, m.groups())
        if i not in range(7):
            continue
        if i in result or not LO <= start <= HI or not LO <= end <= HI or start == end:
            raise ValueError('标定重复、超界或行程为零，拒绝跟随')
        result[i] = dict(start=start, middle=middle, end=end)
    if set(result) != set(range(7)):
        raise ValueError('未读到全部 ID0–6 的有效标定；禁止使用默认坐标')
    return result


def parse_position(text, ident):
    if 'assumed' in text.lower() or 'FAILED' in text.upper():
        raise ValueError('位置读取失败或为 assumed，禁止继续下发')
    matches = re.findall(r'(?m)^ID\s+%d\s+pos=(-?\d+)\s*$' % ident, text)
    if len(matches) != 1:
        raise ValueError('ID%d 未返回唯一有效位置' % ident)
    value = int(matches[0])
    # 当前固件会把 -1 失败哨兵当成有效值，网页适配层明确拒绝。
    if value == -1 or not LO <= value <= HI:
        raise ValueError('ID%d 位置为失败值或超界' % ident)
    return value


def response_complete(command, text):
    """只接受换行结尾的完整响应，不把被分包的数字当作最终位置。"""
    lines = text.split('\n')[:-1]
    if command == 'list':
        ids = set()
        for line in lines:
            match = re.fullmatch(r'ID\s+(\d+)\s+saved:\s+start=-?\d+\s+middle=-?\d+\s+end=-?\d+', line.strip())
            if match:
                ids.add(int(match[1]))
        return set(range(7)).issubset(ids)
    if command == 'scan':
        return any(line.strip() == 'scan done' for line in lines)
    match = re.fullmatch(r'pos ([0-6])', command)
    if match:
        # 包括失败回复：尽早交给 parse_position 拒绝，不等待整个超时窗口。
        prefix = r'ID\s+%s\s+pos=' % match[1]
        return any(re.match(prefix, line.strip()) for line in lines)
    raise ValueError('不支持的串口查询')


class AsciiHand:
    def __init__(self, port):
        import serial
        # 小超时只用于等一个串口片段；query 的总截止时间仍独立检查。
        self.serial = serial.Serial(port=None, baudrate=921600, timeout=.01, write_timeout=.2)
        self.serial.port = port
        self.serial.dtr = False
        self.serial.rts = False
        try:
            self.serial.open()
            time.sleep(2)
            self.serial.reset_input_buffer()
        except Exception:
            self.close()
            raise

    def write(self, command):
        payload = (command + '\n').encode('ascii')
        if self.serial.write(payload) != len(payload):
            raise OSError('串口仅写入部分数据')

    def query(self, command, timeout):
        self.serial.reset_input_buffer()
        self.write(command)
        deadline = time.monotonic() + timeout
        out = bytearray()
        while time.monotonic() < deadline:
            out.extend(self.serial.read(self.serial.in_waiting or 1))
            if len(out) > 16384:
                raise ValueError('串口响应异常过长')
            text = out.decode('utf-8', errors='replace')
            if response_complete(command, text):
                return text
        raise TimeoutError('串口 %s 未在 %.2f 秒内返回完整响应' % (command, timeout))

    def calibrate(self):
        calibration = parse_calibration(self.query('list', 1.2))
        scanned = self.query('scan', 1.5)
        if set(map(int, re.findall(r'found ID\s+(\d+)', scanned))) != set(range(7)):
            raise ValueError('在线 ID 必须恰好为 0–6，请检查硬件/供电/ID')
        return calibration

    def position(self, ident):
        return parse_position(self.query('pos %d' % ident, .35), ident)

    def close(self):
        if getattr(self, 'serial', None) is not None:
            self.serial.close()


class Controller:
    def __init__(self, allow_motion=False, demo=False, source_factory=None, hand_factory=AsciiHand):
        self.demo = demo
        self.allow_motion = bool(allow_motion and not demo)
        self.source_factory = source_factory
        self.hand_factory = hand_factory
        self.lock = threading.RLock()
        self.jobs = queue.PriorityQueue()
        self.counter = 0
        self.epoch = 0
        self.closed = threading.Event()
        self.source = None
        self.hand = None
        self.calibration = {}
        self.last_sent = None
        self.last_write = 0
        self.last_poll = 0
        self.poll_id = 0
        self.owner = None
        self.heartbeat = 0
        self.latest = None
        self.sequence = 0
        self.state = dict(vision='off', connected=False, following=False, port='', error='',
                          notice='仅停止下发不会关断扭矩，不等于硬件急停。', last_command=None)
        self.thread = threading.Thread(target=self._run, daemon=True, name='single-hardware-owner')
        self.thread.start()

    def snapshot(self, client=None):
        with self.lock:
            frame = self.latest
            if frame and time.monotonic() - frame['captured_at'] > FRAME_TIMEOUT:
                frame = None
            state = {**self.state, 'allow_motion': self.allow_motion, 'demo': self.demo,
                     'can_control': self.owner in (None, client), 'frame': frame,
                     'defaults': {'torque': FOLLOW_TORQUE, 'speed': FOLLOW_SPEED},
                     'follow_profile': 'original_targets'}
            return state

    def _pause(self, reason):
        self.state['following'] = False
        self.last_sent = None
        self.state['last_command'] = None
        self.state['notice'] = reason + '；已停止继续下发，不会自动恢复。扭矩可能仍开启，必要时切断动力电源。'

    def heartbeat_from(self, client):
        with self.lock:
            if client == self.owner:
                self.heartbeat = time.monotonic()
                return True
            return False

    def submit(self, action, body, client):
        with self.lock:
            # 无论其他任务是否阻塞，停止操作先撤销运动许可；之后再由线程清理资源。
            if action in ('stop_follow', 'stop_vision', 'disconnect') and client == self.owner:
                self.epoch += 1
                self._pause('用户停止')
            self.counter += 1
            future = Future()
            priority = 0 if action in ('stop_follow', 'stop_vision', 'disconnect') else 1
            self.jobs.put((priority, self.counter, action, body, client, self.epoch, future))
            return future

    def _check_lease(self):
        if self.owner and time.monotonic()-self.heartbeat > LEASE_SECONDS:
            if self.state['following']:
                self._pause('网页心跳超时')
            # 允许另一标签页接管，但从不自动恢复运动。
            self.owner = None
            self.epoch += 1

    def _claim(self, client):
        self._check_lease()
        if self.owner not in (None, client):
            raise ValueError('另一个网页正在操作此服务，请先在原页面停止并关闭')
        self.owner = client
        self.heartbeat = time.monotonic()

    def _positions(self):
        positions = [self.hand.position(i) for i in range(7)]
        for i, value in enumerate(positions):
            c = self.calibration[i]
            if not min(c['start'], c['end']) <= value <= max(c['start'], c['end']):
                raise ValueError('ID%d 实测位置不在已保存的标定行程内，拒绝跟随' % i)
        return positions

    def _execute(self, action, body, client, epoch):
        with self.lock:
            self._claim(client)
            if epoch != self.epoch:
                raise ValueError('操作已取消，请重试')
            self.state['error'] = ''
        if action == 'start_vision':
            if self.source:
                return
            with self.lock:
                self.state['vision'] = 'starting'
            if self.source_factory:
                source = self.source_factory()
            else:
                from web_vision import DemoSource, RGBDSource
                source = DemoSource() if self.demo else RGBDSource()
            try:
                source.start()
                self.source = source
                with self.lock:
                    self.state['vision'] = 'on'
                    self.latest = None
            except Exception:
                source.close()
                with self.lock:
                    self.state['vision'] = 'off'
                raise
        elif action == 'stop_vision':
            self._close_source()
        elif action == 'connect':
            if not self.allow_motion:
                raise ValueError('真机入口未开放。确认硬件后以 --allow-motion 重启服务；演示模式不允许连接')
            if body.get('confirmed') is not True:
                raise ValueError('请先确认固件、标定、硬件状态和动力切断手段')
            port = body.get('port', '')
            if not isinstance(port, str) or not re.fullmatch(r'COM[1-9]\d{0,2}', port.upper()):
                raise ValueError('请输入实际 Windows 串口，例如 COM19')
            with self.lock:
                self._pause('正在连接串口')
            self._close_hand()
            hand = self.hand_factory(port.upper())
            try:
                self.calibration = hand.calibrate()
                self.hand = hand
                self._positions()
                with self.lock:
                    self.state.update(connected=True, port=port.upper())
                if self.source:
                    self.source.reset()
            except Exception:
                hand.close()
                self.hand = None
                self.calibration = {}
                raise
        elif action == 'disconnect':
            self._close_hand()
        elif action == 'start_follow':
            if not self.allow_motion or not self.hand or not self.source:
                raise ValueError('请先开启视觉并连接通过检查的灵巧手')
            if body.get('confirmed') is not True:
                raise ValueError('必须确认真实运动风险')
            torque, speed = body.get('torque'), body.get('speed')
            if type(torque) is not int or not 1 <= torque <= 1023 or type(speed) is not int or not 100 <= speed <= 32767:
                raise ValueError('请输入经实物验证的 tor(1–1023) 和 spd(100–32767)，不是力/转矩物理单位')
            with self.lock:
                if self.state['following']:
                    raise ValueError('跟随已经运行，请先停止')
                if not self.latest or not self.latest['landmarks'] or time.monotonic()-self.latest['captured_at'] > FRAME_TIMEOUT:
                    raise ValueError('没有新鲜有效的手部识别结果')
            positions = self._positions()
            with self.lock:
                self._check_lease()
                if epoch != self.epoch or self.owner != client:
                    raise ValueError('授权已失效，请重新操作')
                self.hand.write('tor %d' % torque)
                self.hand.write('spd %d' % speed)
                self.last_sent = positions
                self.last_write = time.monotonic()
                self.last_poll = 0
                self.source.reset()
                # 位置检查耗时较长：必须等待之后重新采集的新帧再下发。
                self.arm_time = time.monotonic()
                self.state.update(following=True, notice='原脚本目标直发模式（无额外20-count限步）；停止下发不是硬件急停。')
        elif action == 'stop_follow':
            pass
        else:
            raise ValueError('未知操作')

    def _close_hand(self):
        with self.lock:
            self._pause('串口断开')
            self.state.update(connected=False, port='')
            hand, self.hand = self.hand, None
            self.calibration = {}
        if hand:
            hand.close()

    def _close_source(self):
        with self.lock:
            self._pause('视觉已停止')
            source, self.source = self.source, None
            self.state['vision'] = 'off'
            self.latest = None
        if source:
            source.close()

    def _publish_and_send(self, frame):
        now = time.monotonic()
        captured = frame.get('captured_at', now)
        landmarks = frame.get('landmarks', [])
        if landmarks and (len(landmarks) != 21 or not all(all(isinstance(p.get(k), (int, float)) and math.isfinite(p[k]) for k in ('x','y','z')) for p in landmarks)):
            raise ValueError('识别关键点无效')
        with self.lock:
            self.sequence += 1
            self.latest = {**frame, 'jpeg': base64.b64encode(frame['jpeg']).decode('ascii'),
                           'captured_at': captured, 'sequence': self.sequence}
            self._check_lease()
            if not self.state['following']:
                return
            if not landmarks or now-captured > FRAME_TIMEOUT:
                self._pause('手部丢失或视频超时')
                return
            if captured <= self.arm_time or now-self.last_write < SEND_INTERVAL:
                return
            targets = frame.get('targets')
            if not isinstance(targets, list) or len(targets) != 7 or any(type(t) is not int for t in targets):
                raise ValueError('映射目标缺失或无效')
            for i, target in enumerate(targets):
                c = self.calibration[i]
                if not min(c['start'], c['end']) <= target <= max(c['start'], c['end']):
                    raise ValueError('映射目标越过现场标定行程')
            # 与原 CLI 相同：发送映射层已经过 One Euro / 死区处理的目标，
            # 不再叠加 20-count 步进。实际速度交给 spd 和舵机固件。
            command_targets = list(targets)
            self.hand.write('absall ' + ','.join(map(str, command_targets)))
            self.last_sent = command_targets
            self.last_write = time.monotonic()
            self.state['last_command'] = command_targets
        # 轮询真实位置，仅用于通信有效性检查，不冒充力反馈。
        if now-self.last_poll > .5:
            self.hand.position(self.poll_id)
            self.poll_id = (self.poll_id+1) % 7
            self.last_poll = time.monotonic()

    def _run(self):
        last_frame = time.monotonic()
        while not self.closed.is_set():
            try:
                # 视觉已开启时不额外空等10ms，避免人为降低识别/下发频率。
                _, _, action, body, client, epoch, future = self.jobs.get(timeout=0 if self.source else .01)
            except queue.Empty:
                future = None
            if future:
                try:
                    self._execute(action, body, client, epoch)
                    future.set_result(True)
                except Exception as exc:
                    with self.lock:
                        self._pause('操作失败')
                        self.state['error'] = str(exc)
                    future.set_exception(ValueError(str(exc)))
            with self.lock:
                self._check_lease()
            if not self.source:
                last_frame = time.monotonic()
                continue
            try:
                frame = self.source.read(self.calibration)
                if frame is not None:
                    last_frame = time.monotonic()
                    self._publish_and_send(frame)
                elif time.monotonic()-last_frame > FRAME_TIMEOUT:
                    with self.lock:
                        self._pause('摄像头长时间无帧')
                        self.latest = None
            except Exception as exc:
                with self.lock:
                    self.state['error'] = str(exc)
                self._close_source()
                self._close_hand()
        self._close_source()
        self._close_hand()
        while not self.jobs.empty():
            *_, future = self.jobs.get_nowait()
            future.set_exception(ValueError('服务已停止'))

    def close(self):
        with self.lock:
            self.epoch += 1
            self._pause('服务退出')
        self.closed.set()
        self.thread.join(timeout=6)


def make_server(controller, dist, port=8765):
    token = secrets.token_urlsafe(32)
    dist = Path(dist).resolve()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            if self.command == 'POST' or args and str(args[1]) not in ('200', '304'):
                super().log_message(fmt, *args)

        def _local(self):
            host = self.headers.get('Host', '')
            allowed = {'127.0.0.1:%d' % self.server.server_port, 'localhost:%d' % self.server.server_port}
            return host in allowed and self.headers.get('Origin', 'http://'+host) == 'http://'+host and self.headers.get('Sec-Fetch-Site', 'same-origin') != 'cross-site'

        def _reply(self, status, payload, content_type='application/json; charset=utf-8'):
            if not isinstance(payload, bytes):
                payload = json.dumps(payload, ensure_ascii=False, allow_nan=False).encode('utf-8')
            self.send_response(status)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(payload)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.send_header('Cross-Origin-Resource-Policy', 'same-origin')
            self.send_header('X-Frame-Options', 'DENY')
            self.end_headers()
            try:
                self.wfile.write(payload)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_GET(self):
            if not self._local():
                return self._reply(403, {'error': '仅允许本机同源访问'})
            path = unquote(urlsplit(self.path).path)
            if path == '/api/state':
                return self._reply(200, {**controller.snapshot(self.headers.get('X-Client-Id')), 'token': token})
            if path == '/api/ports':
                try:
                    from serial.tools import list_ports
                    ports = [{'port': p.device, 'description': p.description} for p in list_ports.comports()]
                    return self._reply(200, {'ports': ports})
                except ImportError:
                    return self._reply(200, {'ports': [], 'error': '未安装 pyserial'})
            if path.startswith('/api/'):
                return self._reply(404, {'error': '接口不存在'})
            file = (dist / ('index.html' if path == '/' else path.lstrip('/'))).resolve()
            if not file.is_relative_to(dist) or not file.is_file():
                return self._reply(404, '请先在 frontend 中运行 npm ci 和 npm run build。'.encode('utf-8'), 'text/plain; charset=utf-8')
            import mimetypes
            mime = {'.js': 'text/javascript', '.mjs': 'text/javascript', '.css': 'text/css'}.get(file.suffix, mimetypes.guess_type(file.name)[0] or 'application/octet-stream')
            return self._reply(200, file.read_bytes(), mime)

        def do_POST(self):
            if not self._local() or not secrets.compare_digest(self.headers.get('X-Control-Token', ''), token):
                return self._reply(403, {'error': '同源或控制令牌校验失败，请刷新本机网页'})
            try:
                length = int(self.headers.get('Content-Length', '0'))
                if not 0 < length <= 4096:
                    raise ValueError('请求体长度无效')
                body = json.loads(self.rfile.read(length))
                if not isinstance(body, dict):
                    raise ValueError('请求体必须是对象')
                client = body.get('client_id')
                if not isinstance(client, str) or not re.fullmatch(r'[a-zA-Z0-9-]{16,80}', client):
                    raise ValueError('客户端标识无效')
                path = urlsplit(self.path).path
                if path == '/api/heartbeat':
                    return self._reply(200, {'owner': controller.heartbeat_from(client)})
                if path != '/api/control':
                    return self._reply(404, {'error': '接口不存在'})
                action = body.get('action')
                if action not in ('start_vision', 'stop_vision', 'connect', 'disconnect', 'start_follow', 'stop_follow'):
                    raise ValueError('操作不在白名单')
                future = controller.submit(action, body, client)
                try:
                    future.result(timeout=10)
                except TimeoutError:
                    controller.submit('stop_follow', {}, client)
                    raise ValueError('操作超时，已撤销运动许可；请检查状态后重试')
                return self._reply(200, {'ok': True})
            except (ValueError, TypeError, json.JSONDecodeError) as exc:
                return self._reply(400, {'error': str(exc)})

    server = ThreadingHTTPServer(('127.0.0.1', port), Handler)
    server.daemon_threads = True
    return server


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=8765, help='本地网页端口，不是串口')
    parser.add_argument('--demo', action='store_true', help='明确标记的模拟画面，禁止串口连接')
    parser.add_argument('--allow-motion', action='store_true', help='确认硬件状态后开放网页真机入口，仍需网页单独确认')
    args = parser.parse_args()
    controller = Controller(allow_motion=args.allow_motion, demo=args.demo)
    server = make_server(controller, Path(__file__).resolve().parents[1] / 'frontend' / 'dist', args.port)
    print('打开 http://127.0.0.1:%d/ （按 Ctrl+C 退出）' % server.server_port, flush=True)
    print('模式：%s；停止下发不关断扭矩，不是硬件急停。' % ('演示，禁止运动' if args.demo else '真机入口已开放但默认不跟随' if args.allow_motion else '仅视觉，真机入口禁用'), flush=True)
    try:
        server.serve_forever(poll_interval=.2)
    except KeyboardInterrupt:
        pass
    finally:
        controller.close()
        server.server_close()


if __name__ == '__main__':
    main()
