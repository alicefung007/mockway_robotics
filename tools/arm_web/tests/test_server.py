"""Exercise the real HTTP parser with in-memory requests and no network listener."""
import io
import json
from pathlib import Path
from types import SimpleNamespace
import sys
import unittest
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from server import Arm, Handler, STATIC


class Request:
    def __init__(self, message):
        self.message = message
        self.output = bytearray()

    def makefile(self, mode, buffering):
        return io.BytesIO(self.message)

    def sendall(self, data):
        self.output.extend(data)


class ApiTests(unittest.TestCase):
    def setUp(self):
        self.server = SimpleNamespace(host='127.0.0.1:8765', arm=Arm(),
                                      files={'/': STATIC / 'index.html'})
        self.addCleanup(self.server.arm.close)

    def request(self, msg=None, *, path='/api/control', host='127.0.0.1:8765',
                origin='http://127.0.0.1:8765', mime='application/json'):
        method = 'GET' if msg is None else 'POST'
        body = b'' if msg is None else json.dumps(msg).encode()
        headers = (f"{method} {path} HTTP/1.1\r\nHost: {host}\r\nOrigin: {origin}\r\n"
                   f"Content-Type: {mime}\r\nContent-Length: {len(body)}\r\n\r\n")
        req = Request(headers.encode() + body)
        Handler(req, ('127.0.0.1', 8765), self.server)
        head, data = bytes(req.output).split(b'\r\n\r\n', 1)
        status = int(head.split()[1])
        return status, json.loads(data) if b'application/json' in head else data

    def test_static_files_are_allowlisted(self):
        self.assertIn('机械臂控制台'.encode(), self.request(path='/')[1])
        self.assertEqual(self.request(path='/../controller.py')[0], 404)

    def test_untrusted_browser_requests_never_reach_controller(self):
        self.server.arm.handle = Mock()
        for invalid in [dict(host='other.test'), dict(origin='null'),
                        dict(origin='https://other.test'), dict(mime='text/plain')]:
            self.assertEqual(self.request(dict(op='stop', client='test'), **invalid)[0], 403)
        self.assertEqual(self.request(['poll'])[0], 400)
        self.assertEqual(self.request(dict(payload='x'*2100))[0], 400)
        self.server.arm.handle.assert_not_called()

    def test_json_poll_and_stop_invalidate_stale_commands(self):
        code, state = self.request(dict(op='poll', client='test'))
        self.assertEqual(code, 200)
        self.assertEqual(len(state['transforms']), 7)
        self.assertEqual(self.request(dict(op='stop', client='test'))[0], 200)
        msg = dict(op='jog', client='test', seq=1, epoch=state['epoch'], at=state['at'],
                   axis=0, value=3)
        self.assertEqual(self.request(msg)[0], 400)
        self.assertIsNone(self.server.arm.jog)
