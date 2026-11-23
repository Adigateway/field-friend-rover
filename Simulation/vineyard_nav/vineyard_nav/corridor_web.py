"""
Web page for the indoor test mode (corridor.py): live top view of what the rover sees, START,
a big STOP, and the speed. Standard library only; used by corridor_node.py (on the rover) and
corridor_sim.py (laptop).

  GET  /          the page
  GET  /state     runner status + what it sees (also the page's heartbeat: no request for
                  `heartbeat_timeout` s while driving = stop)
  GET  /state?peek=1   the same without the view, and NOT a heartbeat (the control app's
                  status badge uses it: only the page that shows the rover may keep it driving)
  Other pages (the control app on port 8080) may call these: CORS is allowed.
  POST /start     start following
  POST /stop      stop now
  POST /speed     {"v": m/s}  (capped at max_speed)
  POST /spin      {"w": rad/s}  turn speed on the spot (0.3 .. max_spin_turn)
"""
import json
import os
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PAGE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'web', 'corridor.html')


class CorridorWeb:
    def __init__(self, runner, lock, now, port=8095, host='0.0.0.0', on_stop=None, info=None):
        """runner: CorridorRunner; lock: held for every runner call; now(): the runner's clock;
        on_stop(): called right after STOP (e.g. to send a zero command at once);
        info: extra settings shown on the page (LiDAR position, ...)."""
        self.runner, self.lock, self.now = runner, lock, now
        self.on_stop = on_stop
        self.info = info or {}
        handler = type('Handler', (_Handler,), {'web': self})
        self.httpd = ThreadingHTTPServer((host, port), handler)
        self.httpd.daemon_threads = True

    def start(self):
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
        return self

    def stop(self):
        self.httpd.shutdown()


class _Handler(BaseHTTPRequestHandler):
    web = None

    def log_message(self, *args):
        pass

    def _send(self, code, body, ctype='application/json'):
        data = body if isinstance(body, bytes) else json.dumps(body).encode()
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Access-Control-Allow-Origin', '*')
        self.end_headers()
        self.wfile.write(data)

    def do_OPTIONS(self):                       # CORS preflight from the control app
        self.send_response(204)
        self.send_header('Access-Control-Allow-Origin', '*')
        self.send_header('Access-Control-Allow-Methods', 'GET, POST, OPTIONS')
        self.send_header('Access-Control-Allow-Headers', 'Content-Type')
        self.send_header('Content-Length', '0')
        self.end_headers()

    def do_GET(self):
        web = self.web
        path, _, query = self.path.partition('?')
        if path in ('/', '/index.html'):
            with open(PAGE, 'rb') as f:
                return self._send(200, f.read(), 'text/html; charset=utf-8')
        if path == '/state':
            peek = 'peek=1' in query
            with web.lock:
                if not peek:
                    web.runner.heartbeat(web.now())
                st = web.runner.status(with_view=not peek)
            st['info'] = web.info
            return self._send(200, st)
        self._send(404, {'error': 'not found'})

    def do_POST(self):
        web = self.web
        path = self.path.split('?')[0]
        try:
            n = int(self.headers.get('Content-Length') or 0)
            body = json.loads(self.rfile.read(n) or b'{}')
        except ValueError:
            body = {}
        if path == '/stop':
            with web.lock:
                web.runner.stop(str(body.get('reason') or 'STOP pressed'))
            if web.on_stop:
                web.on_stop()
            return self._send(200, {'ok': True, 'message': 'stopped'})
        if path == '/start':
            with web.lock:
                web.runner.heartbeat(web.now())
                ok, msg = web.runner.start(web.now())
            return self._send(200, {'ok': ok, 'message': msg})
        if path == '/spin':
            try:
                with web.lock:
                    w = web.runner.set_spin(float(body.get('w')))
            except (TypeError, ValueError):
                return self._send(400, {'error': 'w must be a number'})
            return self._send(200, {'ok': True, 'spin_turn': w})
        if path == '/speed':
            try:
                with web.lock:
                    v = web.runner.set_speed(float(body.get('v')))
            except (TypeError, ValueError):
                return self._send(400, {'error': 'v must be a number'})
            return self._send(200, {'ok': True, 'speed': v})
        self._send(404, {'error': 'not found'})
