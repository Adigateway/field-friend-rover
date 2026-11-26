"""
A tiny stand-in for rosbridge (port 9090) on the laptop, so the control app (index.html) can
drive the simulated rover with its keys and show the e-stop / battery / motor chips. Standard
library only. It understands just what the control app sends:

  {"op": "advertise", ...}                                   ignored
  {"op": "subscribe", "topic": ..}                           that topic is sent to this client
  {"op": "publish", "topic": "/cmd_vel", "msg": Twist}       -> on_cmd(v, w)

and it sends /robot_brain/estop, /battery and /odrive/telemetry from `topics()` a few times a
second. Not a real rosbridge: no services, no fragmentation, text frames only.
"""
import base64
import hashlib
import json
import socketserver
import struct
import threading
import time

GUID = '258EAFA5-E914-47DA-95CA-C5AB0DC85B11'


class FakeRosbridge:
    def __init__(self, on_cmd, topics, port=9090, host='0.0.0.0', rate=5.0):
        """on_cmd(v, w): a /cmd_vel message; topics(): {topic: msg dict} to send now."""
        self.on_cmd, self.topics, self.rate = on_cmd, topics, rate
        handler = type('Handler', (_Handler,), {'bridge': self})
        socketserver.ThreadingTCPServer.allow_reuse_address = True
        self.server = socketserver.ThreadingTCPServer((host, port), handler)
        self.server.daemon_threads = True

    def start(self):
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        return self

    def stop(self):
        self.server.shutdown()


class _Handler(socketserver.StreamRequestHandler):
    bridge = None

    def handle(self):
        self.request.settimeout(None)
        headers = {}
        if not self.rfile.readline():
            return
        while True:
            line = self.rfile.readline().decode(errors='replace').strip()
            if not line:
                break
            k, _, v = line.partition(':')
            headers[k.strip().lower()] = v.strip()
        key = headers.get('sec-websocket-key')
        if not key:
            self.wfile.write(b'HTTP/1.1 400 Bad Request\r\nContent-Length: 0\r\n\r\n')
            return
        accept = base64.b64encode(hashlib.sha1((key + GUID).encode()).digest()).decode()
        self.wfile.write(('HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n'
                          f'Sec-WebSocket-Accept: {accept}\r\n\r\n').encode())
        self.wfile.flush()
        self.wlock, self.subs, self.alive = threading.Lock(), set(), True
        threading.Thread(target=self._sender, daemon=True).start()
        try:
            while True:
                text = self._recv()
                if text is None:
                    break
                if text:
                    self._handle(text)
        except (OSError, ValueError):
            pass
        finally:
            self.alive = False

    def _handle(self, text):
        try:
            m = json.loads(text)
        except ValueError:
            return
        if m.get('op') == 'subscribe':
            self.subs.add(m.get('topic'))
        elif m.get('op') == 'publish' and m.get('topic') == '/cmd_vel':
            msg = m.get('msg') or {}
            self.bridge.on_cmd(float(msg.get('linear', {}).get('x', 0.0)), float(msg.get('angular', {}).get('z', 0.0)))

    def _sender(self):
        while self.alive:
            try:
                for topic, msg in self.bridge.topics().items():
                    if topic in self.subs:
                        self._send(json.dumps({'op': 'publish', 'topic': topic, 'msg': msg}))
            except OSError:
                self.alive = False
                return
            time.sleep(1.0 / self.bridge.rate)

    def _recv(self):
        head = self.rfile.read(2)
        if len(head) < 2:
            return None
        op, n = head[0] & 0x0F, head[1] & 0x7F
        if n == 126:
            n = struct.unpack('>H', self.rfile.read(2))[0]
        elif n == 127:
            n = struct.unpack('>Q', self.rfile.read(8))[0]
        mask = self.rfile.read(4) if head[1] & 0x80 else b'\0\0\0\0'
        data = bytearray(self.rfile.read(n))
        for i in range(len(data)):
            data[i] ^= mask[i % 4]
        if op == 0x8:                                 # close
            return None
        if op == 0x9:                                 # ping -> pong
            self._frame(0xA, bytes(data))
            return ''
        return data.decode(errors='replace') if op == 0x1 else ''

    def _send(self, text):
        self._frame(0x1, text.encode())

    def _frame(self, op, data):
        n = len(data)
        head = bytes([0x80 | op]) + (bytes([n]) if n < 126 else
                                     bytes([126]) + struct.pack('>H', n) if n < 65536 else
                                     bytes([127]) + struct.pack('>Q', n))
        with self.wlock:
            self.wfile.write(head + data)
            self.wfile.flush()
