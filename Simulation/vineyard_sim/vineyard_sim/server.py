"""
Small HTTP server for the browser viewer (standard library only).

  GET  /                 viewer page
  GET  /world            rows and all objects (re-fetched when state.world_version changes)
  GET  /state            rover, sensors, collisions (polled ~10 times a second)
  GET  /spec             the vineyard file (rows as GPS A/B points), e.g. for the route planner
  GET  /overlays         extra drawings from navigation code (re-fetched when overlay_version changes)
  POST /operator         {"answer": ".."}  the operator's answer to a question shown by navigation
                         code (an overlay with "question": {"text", "options"}); it reads it from
                         /state -> "operator": {"id", "answer"}
  POST /cmd              {"v": m/s, "w": rad/s, "source": ".."}   drive (same limits as /cmd_vel)
  POST /obstacle         {"x": .., "y": .., "r": ..}   add an obstacle
  POST /obstacle/remove  {"x": .., "y": ..}             remove the nearest obstacle
  POST /estop            {"on": true|false}
  POST /gps              {"mode": "rtk"|"single"}
  POST /lidar            {"model": "360"|"mid70"}   360° 2D LiDAR or Livox Mid-70 (70° cone ahead)
  POST /reset            rover back to the start (obstacles stay)
  GET  /faults           the fault modes there are, with what each one simulates
  POST /faults           {"gps": "off", "lidar": "ok", ...}  break a sensor (or the motors) on
                         purpose; {"all": "ok"} repairs everything
  POST /overlay/<name>   {"lines": [{"points": [[x, y], ..], "color", "width", "dash", "arrow"}],
                          "points": [{"x", "y", "color", "label"}]}   draw on the map; null removes
                         colors: CSS names or viewer tokens like "route", "route2", "obstacle"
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
        self.overlays = {}
        self.overlay_version = 0
        self.operator = {'id': 0, 'answer': None}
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
                state = sim.state()
            state['overlay_version'] = self.srv.overlay_version
            state['operator'] = self.srv.operator
            self._send(200, state)
        elif path == '/spec':
            self._send(200, sim.world.spec)
        elif path == '/faults':
            from vineyard_sim.sim import FAULTS
            self._send(200, {'modes': FAULTS, 'now': sim.faults})
        elif path == '/overlays':
            self._send(200, self.srv.overlays)
        else:
            self._send(404, {'error': 'not found'})

    def do_POST(self):
        sim, lock = self.srv.sim, self.srv.lock
        try:
            n = int(self.headers.get('Content-Length') or 0)
            raw = self.rfile.read(n)
            body = json.loads(raw) if raw else {}
        except (ValueError, json.JSONDecodeError):
            return self._send(400, {'error': 'bad JSON'})
        path = self.path.split('?')[0]
        if path == '/operator':
            self.srv.operator = {'id': self.srv.operator['id'] + 1, 'answer': str(body.get('answer'))}
            return self._send(200, {'ok': True})
        if path.startswith('/overlay/'):
            name = path[len('/overlay/'):]
            if body is None:
                self.srv.overlays.pop(name, None)
            elif not isinstance(body, dict):
                return self._send(400, {'error': 'overlay must be an object or null'})
            else:
                self.srv.overlays[name] = body
            self.srv.overlay_version += 1
            return self._send(200, {'ok': True})
        try:
            with lock:
                if path == '/cmd':
                    sim.set_cmd(float(body.get('v', 0)), float(body.get('w', 0)), str(body.get('source', 'keyboard')))
                elif path == '/obstacle':
                    sim.world.add(float(body['x']), float(body['y']),
                                  float(body.get('r', 0.25)), 'obstacle')
                elif path == '/obstacle/remove':
                    sim.world.remove_obstacle_near(float(body['x']), float(body['y']))
                elif path == '/estop':
                    sim.estop = bool(body.get('on'))
                elif path == '/lidar':
                    sim.set_lidar(str(body.get('model', '360')))
                elif path == '/gps':
                    sim.gps.set_mode(body.get('mode', 'rtk'))
                elif path == '/faults':
                    if body.get('all') == 'ok':
                        body = {k: 'ok' for k in sim.faults}
                    for sensor, mode in body.items():
                        sim.set_fault(str(sensor), str(mode))
                elif path == '/reset':
                    sim.reset()
                else:
                    return self._send(404, {'error': 'not found'})
        except (KeyError, TypeError, ValueError) as e:
            return self._send(400, {'error': str(e)})
        self._send(200, {'ok': True})
