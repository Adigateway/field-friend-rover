"""
Small HTTP server for the browser viewer (standard library only).

  GET  /                 viewer page
  GET  /world            rows and all objects (re-fetched when state.world_version changes)
  GET  /state            rover, sensors, collisions (polled ~10 times a second)
  POST /cmd              {"v": m/s, "w": rad/s}   drive from the keyboard (same limits as /cmd_vel)
  POST /obstacle         {"x": .., "y": .., "r": ..}   add an obstacle
  POST /obstacle/remove  {"x": .., "y": ..}             remove the nearest obstacle
  POST /estop            {"on": true|false}
  POST /gps              {"mode": "rtk"|"single"}
  POST /reset            rover back to the start (obstacles stay)
"""
import json
import os
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

VIEWER = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'web', 'viewer.html')


class SimServer:
    def __init__(self, sim, lock, port=8090, host='0.0.0.0'):
        self.sim = sim
        self.lock = lock
        handler = type('Handler', (_Handler,), {'srv': self})
        self.httpd = ThreadingHTTPServer((host, port), handler)
        self.httpd.daemon_threads = True

    def start(self):
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
        return self

    def stop(self):
        self.httpd.shutdown()


class _Handler(BaseHTTPRequestHandler):
    srv = None

    def log_message(self, *args):
        pass

    def _send(self, code, body, ctype='application/json'):
        data = body if isinstance(body, bytes) else json.dumps(body).encode()
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        sim, lock = self.srv.sim, self.srv.lock
        path = self.path.split('?')[0]
        if path in ('/', '/index.html'):
            with open(VIEWER, 'rb') as f:
                self._send(200, f.read(), 'text/html; charset=utf-8')
        elif path == '/world':
            with lock:
                self._send(200, sim.world.to_json())
        elif path == '/state':
            with lock:
                self._send(200, sim.state())
        else:
            self._send(404, {'error': 'not found'})

    def do_POST(self):
        sim, lock = self.srv.sim, self.srv.lock
        try:
            n = int(self.headers.get('Content-Length') or 0)
            body = json.loads(self.rfile.read(n) or b'{}')
        except (ValueError, json.JSONDecodeError):
            return self._send(400, {'error': 'bad JSON'})
        path = self.path.split('?')[0]
        try:
            with lock:
                if path == '/cmd':
                    sim.set_cmd(float(body.get('v', 0)), float(body.get('w', 0)), 'keyboard')
                elif path == '/obstacle':
                    sim.world.add(float(body['x']), float(body['y']),
                                  float(body.get('r', 0.25)), 'obstacle')
                elif path == '/obstacle/remove':
                    sim.world.remove_obstacle_near(float(body['x']), float(body['y']))
                elif path == '/estop':
                    sim.estop = bool(body.get('on'))
                elif path == '/gps':
                    sim.gps.set_mode(body.get('mode', 'rtk'))
                elif path == '/reset':
                    sim.reset()
                else:
                    return self._send(404, {'error': 'not found'})
        except (KeyError, TypeError, ValueError) as e:
            return self._send(400, {'error': str(e)})
        self._send(200, {'ok': True})
