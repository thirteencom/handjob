"""无需相机/舵机的适配层测试。py -3.12 -m unittest discover -s tests -v"""
import json
from pathlib import Path
import sys
import threading
import time
import unittest
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from web_server import (Controller, make_server, parse_calibration, parse_position,
                        LEASE_SECONDS, AsciiHand, response_complete,
                        FOLLOW_TORQUE, FOLLOW_SPEED, SEND_INTERVAL)

CLIENT = 'test-client-00000001'
CAL = {i: {'start': 100, 'middle': 0, 'end': 1000} for i in range(7)}


class Source:
    def __init__(self):
        self.has_hand = True
        self.fail = False
        self.no_frames = False
        self.target = 900
        self.closed = False

    def start(self): pass
    def reset(self): pass
    def close(self): self.closed = True
    def read(self, calibration):
        time.sleep(.01)
        if self.fail: raise RuntimeError('camera failed')
        if self.no_frames: return None
        return dict(jpeg=b'fake-test-jpeg', width=640, height=480,
                    landmarks=[dict(x=.5,y=.5,z=0.)]*21 if self.has_hand else [],
                    targets=[self.target]*7 if calibration else None, features={},
                    captured_at=time.monotonic())


class Hand:
    def __init__(self, port):
        self.commands = []
        self.closed = False
        self.fail = False
    def calibrate(self): return CAL.copy()
    def position(self, i):
        if self.fail: raise OSError('read failed')
        return 100
    def write(self, command):
        if self.fail: raise OSError('write failed')
        self.commands.append(command)
    def close(self): self.closed = True


def wait_for(predicate, timeout=2):
    deadline = time.monotonic()+timeout
    while time.monotonic() < deadline:
        if predicate(): return
        time.sleep(.01)
    raise AssertionError('condition timed out')


class ServiceTests(unittest.TestCase):
    def setUp(self):
        self.source = Source()
        self.c = Controller(True, source_factory=lambda:self.source, hand_factory=Hand)
    def tearDown(self): self.c.close()
    def command(self, action, **kw): return self.c.submit(action, kw, CLIENT).result(3)
    def prepare(self):
        self.command('start_vision')
        self.command('connect', port='COM19', confirmed=True)
        wait_for(lambda: self.c.latest is not None)
    def start_follow(self): self.command('start_follow', torque=200, speed=400, confirmed=True)
    def test_default_and_demo_disable_motion(self):
        for controller in (Controller(), Controller(True, demo=True)):
            try:
                with self.assertRaises(ValueError):
                    controller.submit('connect', dict(port='COM19',confirmed=True), CLIENT).result(2)
                self.assertFalse(controller.snapshot()['connected'])
            finally: controller.close()
    def test_connect_is_read_only_and_start_requires_confirmation(self):
        self.prepare()
        self.assertEqual(self.c.hand.commands, [])
        with self.assertRaises(ValueError): self.command('start_follow', torque=200, speed=400)
        self.assertEqual(self.c.hand.commands, [])
    def test_original_targets_stop_and_no_automatic_restart(self):
        self.prepare(); hand=self.c.hand
        self.start_follow()
        wait_for(lambda: any(s.startswith('absall') for s in hand.commands))
        target = [int(p) for p in next(s for s in hand.commands if s.startswith('absall')).split()[1].split(',')]
        # 原始位置100 -> 当前映射900：不再被额外限成120。
        self.assertEqual(target, [900]*7)
        self.source.target = 200
        wait_for(lambda: 'absall '+','.join(['200']*7) in hand.commands)
        self.command('stop_follow')
        count=len(hand.commands)
        time.sleep(.12)
        self.assertEqual(count,len(hand.commands))
        self.assertFalse(self.c.snapshot()['following'])
        self.assertNotIn('stopall', hand.commands)
    def test_cli_defaults_exposed_but_motion_does_not_autostart(self):
        state = self.c.snapshot()
        self.assertEqual(state['defaults'], {'torque': FOLLOW_TORQUE, 'speed': FOLLOW_SPEED})
        self.assertEqual(state['defaults'], {'torque': 300, 'speed': 800})
        self.assertEqual(state['follow_profile'], 'original_targets')
        self.assertEqual(SEND_INTERVAL, .03)
        self.assertFalse(state['following'])
    def test_send_interval_still_limits_frequency(self):
        self.prepare()
        with self.c.lock:
            hand = self.c.hand
            # 只让本测试手动喂帧，锁阻止后台线程交错。
            self.c.state['following'] = True
            self.c.arm_time = time.monotonic() - 1
            now = time.monotonic()
            self.c.last_write = now
            self.c.last_poll = now
            frame = dict(jpeg=b'test', landmarks=[dict(x=.5,y=.5,z=0)]*21, targets=[700]*7)
            self.c._publish_and_send({**frame, 'captured_at': now})
            self.assertEqual(hand.commands, [])
            self.c.last_write = now - SEND_INTERVAL - .01
            self.c._publish_and_send({**frame, 'captured_at': time.monotonic()})
            self.assertEqual(hand.commands, ['absall '+','.join(['700']*7)])
            self.c._pause('test finished')
    def test_lost_hand_disarms(self):
        self.prepare(); self.start_follow()
        self.source.has_hand=False
        wait_for(lambda: not self.c.snapshot()['following'])
        self.source.has_hand=True
        time.sleep(.12)
        self.assertFalse(self.c.snapshot()['following'])
    def test_lease_and_other_tab(self):
        self.prepare(); self.start_follow()
        self.c.heartbeat = time.monotonic()-LEASE_SECONDS-.1
        wait_for(lambda:not self.c.snapshot()['following'])
        self.assertIsNone(self.c.owner)
        self.command('stop_follow')
        with self.assertRaises(ValueError):
            self.c.submit('start_vision', {}, 'another-client-00001').result(2)
    def test_bad_target_or_camera_failure_disarms(self):
        self.prepare(); hand=self.c.hand
        self.start_follow(); self.source.target=1001
        wait_for(lambda:not self.c.snapshot()['connected'])
        self.assertTrue(hand.closed)
        self.assertFalse(self.c.snapshot()['following'])
    def test_camera_timeout_and_serial_failure(self):
        self.prepare(); self.start_follow()
        self.source.no_frames=True
        wait_for(lambda:not self.c.snapshot()['following'])
        self.source.no_frames=False
        wait_for(lambda:self.c.latest is not None)
        self.start_follow()
        self.c.hand.fail=True
        wait_for(lambda:not self.c.snapshot()['connected'])
    def test_reject_parameters(self):
        self.prepare()
        for torque,speed in [(0,400),(200,99),(1024,400),(True,400),(200,'400')]:
            with self.assertRaises(ValueError):self.command('start_follow',torque=torque,speed=speed,confirmed=True)
    def test_camera_exception_releases_both_resources(self):
        self.prepare(); hand = self.c.hand
        self.start_follow(); self.source.fail = True
        wait_for(lambda: not self.c.snapshot()['connected'])
        self.assertTrue(hand.closed)
        self.assertFalse(self.c.snapshot()['following'])
    def test_pending_start_is_invalidated_by_stop(self):
        self.prepare()
        # 在工作线程暂时无法取锁时排队，验证优先停止会取消旧的启动请求。
        with self.c.lock:
            start = self.c.submit('start_follow', dict(torque=200,speed=400,confirmed=True), CLIENT)
            stop = self.c.submit('stop_follow', {}, CLIENT)
        stop.result(2)
        with self.assertRaises(ValueError): start.result(2)
        self.assertFalse(self.c.snapshot()['following'])
        self.assertEqual(self.c.hand.commands, [])
    def test_close_releases_resources(self):
        self.prepare(); hand=self.c.hand
        self.c.close()
        self.assertTrue(self.source.closed)
        self.assertTrue(hand.closed)
    def test_http_same_origin_csrf_and_end_to_end(self):
        server=make_server(self.c, Path(__file__).resolve().parents[2]/'frontend'/'dist',0)
        thread=threading.Thread(target=server.serve_forever,daemon=True); thread.start()
        root='http://127.0.0.1:%d'%server.server_port
        try:
            with urlopen(root+'/api/state') as r: data=json.load(r)
            token=data['token']
            def post(body, **headers):
                return urlopen(Request(root+'/api/control',data=json.dumps({'client_id':CLIENT,**body}).encode(),headers={'Content-Type':'application/json',**headers}),timeout=5)
            with self.assertRaises(HTTPError) as ex: post({'action':'start_vision'})
            self.assertEqual(ex.exception.code,403)
            with self.assertRaises(HTTPError) as ex:post({'action':'start_vision'}, **{'X-Control-Token':token,'Origin':'https://evil.example'})
            self.assertEqual(ex.exception.code,403)
            with post({'action':'start_vision'}, **{'X-Control-Token':token}) as r:self.assertTrue(json.load(r)['ok'])
            wait_for(lambda:self.c.latest is not None)
            with urlopen(root+'/api/state') as r:self.assertTrue(json.load(r)['frame']['jpeg'])
            with self.assertRaises(HTTPError) as ex:post({'action':'absall 1,2,3'}, **{'X-Control-Token':token})
            self.assertEqual(ex.exception.code,400)
            req=Request(root+'/api/state',headers={'Host':'evil.example'})
            with self.assertRaises(HTTPError) as ex:urlopen(req)
            self.assertEqual(ex.exception.code,403)
        finally:
            server.shutdown();server.server_close();thread.join(2)


class FakeSerial:
    def __init__(self, chunks):
        self.chunks = list(chunks)
        self.payloads = []
        self.read_count = 0
    def reset_input_buffer(self): pass
    @property
    def in_waiting(self): return len(self.chunks[0]) if self.chunks else 0
    def write(self, payload): self.payloads.append(payload); return len(payload)
    def read(self, count):
        self.read_count += 1
        if self.read_count > 100:
            raise AssertionError('回复已完成但 query 仍在等待')
        return self.chunks.pop(0) if self.chunks else b''


class QueryTests(unittest.TestCase):
    def make_hand(self, chunks):
        hand = AsciiHand.__new__(AsciiHand)
        hand.serial = FakeSerial(chunks)
        return hand
    def test_position_returns_immediately_after_complete_line(self):
        hand = self.make_hand([b'ID 6 pos=9', b'76\r', b'\n'])
        # 时钟固定：若还空等整个0.35秒，本测试会耗尽有限读次数。
        with patch('web_server.time.monotonic', return_value=100):
            self.assertEqual(parse_position(hand.query('pos 6', .35),6),976)
        self.assertEqual(hand.serial.read_count,3)
        self.assertEqual(hand.serial.payloads,[b'pos 6\n'])
    def test_incomplete_position_does_not_return_partial_number(self):
        hand = self.make_hand([b'ID 6 pos=9'])
        with patch('web_server.time.monotonic', side_effect=[100,100.01,100.36]):
            with self.assertRaises(TimeoutError):hand.query('pos 6',.35)
    def test_wrong_id_is_not_accepted(self):
        self.assertFalse(response_complete('pos 6','ID 5 pos=976\n'))
        self.assertFalse(response_complete('pos 6','ID 6 pos=976'))
    def test_failure_response_returns_then_is_rejected(self):
        for reply in [b'ID 6 pos=-1\n',b'ID 6 pos=READ_FAILED\n',b'ID 6 pos=976 (assumed)\n']:
            hand = self.make_hand([reply])
            with patch('web_server.time.monotonic', return_value=100):
                text=hand.query('pos 6',.35)
            with self.assertRaises(ValueError):parse_position(text,6)
    def test_list_completes_only_with_all_saved_ids(self):
        lines=['ID %d saved: start=100 middle=0 end=1000\n'%i for i in range(7)]
        self.assertFalse(response_complete('list',''.join(lines[:6])))
        hand=self.make_hand([line.encode() for line in lines])
        with patch('web_server.time.monotonic', return_value=100):
            self.assertEqual(parse_calibration(hand.query('list',1.2)),CAL)
        self.assertEqual(hand.serial.read_count,7)
    def test_scan_requires_end_marker_not_first_device(self):
        self.assertFalse(response_complete('scan','scan...\n  found ID 0\n'))
        hand=self.make_hand([b'scan...\n  found ID 0\n',b'scan done\n'])
        with patch('web_server.time.monotonic', return_value=100):
            self.assertIn('scan done',hand.query('scan',1.5))
        self.assertEqual(hand.serial.read_count,2)
    def test_oversized_response_rejected(self):
        hand=self.make_hand([b'x'*16385])
        with patch('web_server.time.monotonic', return_value=100):
            with self.assertRaises(ValueError):hand.query('pos 6',.35)


class ParserTests(unittest.TestCase):
    def test_valid_calibration_and_failures(self):
        lines=['ID %d saved: start=100 middle=0 end=1000'%i for i in range(7)]
        self.assertEqual(parse_calibration('\n'.join(lines)),CAL)
        for text in ['\n'.join(lines[:6]), '\n'.join(lines+[lines[0]]), '\n'.join(lines).replace('start=100','start=-32768',1),'\n'.join(lines).replace('end=1000','end=100',1)]:
            with self.assertRaises(ValueError):parse_calibration(text)
    def test_positions(self):
        self.assertEqual(parse_position('ID 0 pos=123\n',0),123)
        for text in ['ID 0 pos=-1','ID 0 pos=32769','ID 0 pos=12 (assumed)','ID 0 pos=READ_FAILED','ID 1 pos=12','ID 0 pos=12\nID 0 pos=13']:
            with self.assertRaises(ValueError):parse_position(text,0)


if __name__ == '__main__':unittest.main()
