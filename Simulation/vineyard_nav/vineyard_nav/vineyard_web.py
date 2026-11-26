"""
HTTP API of the "Vineyard navigation" mode (vineyard_mode.py), port 8096. The page is the
control app's (app_web_build/index.html, port 8080, mode "Vineyard navigation"); CORS is allowed
so it can call this server. Standard library only; used by vineyard_node.py (rover) and
vineyard_mode_sim.py (laptop).

  GET  /state             status + map (also the page's heartbeat: no request for
                          `heartbeat_timeout` s while driving = pause)
  GET  /state?peek=1      the same without the map, and NOT a heartbeat (status badges)
  GET  /routes            saved routes [{name, waypoints, alleys, saved}]
  POST /waypoint/add      average the GPS while standing still, then add the waypoint
  POST /waypoint/undo     remove the last waypoint (or cancel the averaging)
  POST /waypoint/clear    start a new route
  POST /route/save        {"name": ".."}
  POST /route/load        {"name": ".."}
  POST /route/delete      {"name": ".."}
  POST /run               {"restart": false}  start the route, or continue a paused one
  POST /stop              {"reason": ".."}    motors to zero now (a running route pauses)
  POST /answer            {"choice": "detour" | "skip" | "wait"}  blocked in an alley
  GET  /                  -> the control app on port 8080
"""
import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer


class VineyardWeb:
    def __init__(self, mode, lock, now, port=8096, host='0.0.0.0', on_stop=None, info=None, app_port=8080):
        """mode: VineyardMode; lock: held for every call into it; now(): its clock;
        on_stop(): called right after STOP (e.g. to send a zero command at once)."""
        self.mode, self.lock, self.now = mode, lock, now
        self.on_stop = on_stop
        self.info = info or {}
        self.app_port = app_port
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

    def _send(self, code, body, ctype='application/json', headers=()):
        data = body if isinstance(body, bytes) else json.dumps(body).encode()
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Access-Control-Allow-Origin', '*')
        for k, v in headers:
            self.send_header(k, v)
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
            host = (self.headers.get('Host') or 'localhost').split(':')[0]
            url = f'http://{host}:{web.app_port}/?mode=vineyard'
            return self._send(302, {'see': url}, headers=[('Location', url)])
        if path == '/state':
            peek = 'peek=1' in query
            with web.lock:
                if not peek:
                    web.mode.heartbeat(web.now())
                st = web.mode.status(with_view=not peek)
            st['info'] = web.info
            return self._send(200, st)
        if path == '/routes':
            with web.lock:
                return self._send(200, {'routes': web.mode.list_routes(), 'current': web.mode.route_name})
        self._send(404, {'error': 'not found'})

    def do_POST(self):
        web = self.web
        path = self.path.split('?')[0]
        try:
            n = int(self.headers.get('Content-Length') or 0)
            body = json.loads(self.rfile.read(n) or b'{}')
            if not isinstance(body, dict):
                body = {}
        except ValueError:
            body = {}
        if path == '/stop':                      # first, and never behind anything else
            with web.lock:
                ok, msg = web.mode.stop(str(body.get('reason') or 'STOP pressed'))
            if web.on_stop:
                web.on_stop()
            return self._send(200, {'ok': ok, 'message': msg})
        m, name = web.mode, str(body.get('name') or '')
        actions = {
            '/waypoint/add': lambda: m.add_waypoint(web.now()),
            '/waypoint/undo': m.undo_waypoint,
            '/waypoint/clear': m.clear_waypoints,
            '/route/save': lambda: m.save_route(name),
            '/route/load': lambda: m.load_route(name),
            '/route/delete': lambda: m.delete_route(name),
            '/answer': lambda: m.answer(str(body.get('choice'))),
        }
        with web.lock:
            if path == '/run':
                m.heartbeat(web.now())
                ok, msg = m.run(web.now(), restart=bool(body.get('restart')))
            elif path in actions:
                ok, msg = actions[path]()
            else:
                return self._send(404, {'error': 'not found'})
        self._send(200, {'ok': ok, 'message': msg})
