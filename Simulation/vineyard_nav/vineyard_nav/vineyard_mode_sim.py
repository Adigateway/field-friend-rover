#!/usr/bin/env python3
"""
Try the "Vineyard navigation" mode of the control app on the laptop, in the simulated vineyard
(no ROS, no rover). The same page and the same code as on the rover.

  cd Simulation/vineyard_nav
  PYTHONPATH=../vineyard_sim python3 -m vineyard_nav.vineyard_mode_sim
  PYTHONPATH=../vineyard_sim python3 -m vineyard_nav.vineyard_mode_sim --rows 6 --length 25 --gps single

  http://localhost:8080   the control app: choose "Vineyard navigation"
  http://localhost:8090   the simulator: the true vineyard from above. Click to drop an
                          obstacle, Shift+click removes one, Space = the rover's e-stop button

Drive with W A S D in the control app (a stand-in for rosbridge on port 9090 passes the keys
to the simulator). Record the route: at the start and the end of every alley, in the middle
of the alley level with the row ends, press Add waypoint. Save it, drive back to waypoint 1
facing down alley 1, press Run navigation.

The rover is fed like the real one: Livox Mid-70 scan from the front right corner (--lidar,
--laser-x / --laser-y), raw odometry, GPS fixes (RTK by default) and the e-stop.
"""
import argparse
import functools
import math
import os
import threading
import time
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer

from vineyard_nav.fake_rosbridge import FakeRosbridge
from vineyard_nav.row_detect import scan_to_points
from vineyard_nav.vineyard_mode import VineyardMode
from vineyard_nav.vineyard_web import VineyardWeb

APP = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'app_web_build'))


class _Quiet(SimpleHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def end_headers(self):
        self.send_header('Cache-Control', 'no-store')
        super().end_headers()


def main():
    from vineyard_sim.server import SimServer
    from vineyard_sim.sim import Simulation
    from vineyard_sim.standalone import add_world_args, build_world

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    add_world_args(ap)
    ap.set_defaults(rows=5, length=20.0)
    ap.add_argument('--gps', choices=('rtk', 'single'), default='rtk')
    ap.add_argument('--lidar', choices=('360', 'mid70'), default='mid70')
    ap.add_argument('--laser-x', type=float, default=0.3, help='LiDAR ahead of the rover centre (m)')
    ap.add_argument('--laser-y', type=float, default=-0.3, help='LiDAR left of the centre (m, right < 0)')
    ap.add_argument('--speed', type=float, default=1.0, help='faster than real time, e.g. 3')
    ap.add_argument('--routes', default=os.path.expanduser('~/.vineyard_nav_sim/routes'), help='route folder')
    ap.add_argument('--app', default=APP, help='control app folder (app_web_build)')
    ap.add_argument('--app-port', type=int, default=8080)
    ap.add_argument('--port', type=int, default=8096, help='vineyard mode API')
    ap.add_argument('--sim-port', type=int, default=8090)
    ap.add_argument('--bridge-port', type=int, default=9090)
    args = ap.parse_args()

    world = build_world(args)
    sim = Simulation(world, seed=args.seed, gps_mode=args.gps, lidar=args.lidar,
                     lidar_mount=(args.laser_x, args.laser_y))
    lock = threading.Lock()
    mode = VineyardMode(route_dir=args.routes)
    clock = {'t': 0.0}
    SimServer(sim, lock, port=args.sim_port).start()

    def stop_now():
        with lock:
            sim.set_cmd(0.0, 0.0, 'vineyard')
    VineyardWeb(mode, lock, lambda: clock['t'], port=args.port, on_stop=stop_now, app_port=args.app_port,
                info={'laser': [args.laser_x, args.laser_y], 'source': 'simulator'}).start()

    # the control app's keys, through the rosbridge stand-in. Like the motor driver: ignored
    # while the e-stop is pressed; the mission's own commands win while it is running
    def on_cmd(v, w):
        with lock:
            if not mode.navigating or mode.state != 'running':
                sim.set_cmd(v, w, 'keyboard')

    def topics():
        with lock:
            vel = [(sim.v - sim.w * 0.235) / (2 * math.pi * 0.081), (sim.v + sim.w * 0.235) / (2 * math.pi * 0.081)]
            return {
                '/robot_brain/estop': {'data': '{"active": %s, "link_ok": true}' % ('true' if sim.estop else 'false')},
                '/battery': {'percentage': 0.8, 'voltage': 25.2},
                '/odrive/telemetry': {'data': '{"left": {"vel": %.3f, "iq": 0.0}, "right": {"vel": %.3f, "iq": 0.0}, '
                                              '"gap": 0.1, "hold": false}' % (vel[0], vel[1])},
            }
    FakeRosbridge(on_cmd, topics, port=args.bridge_port).start()
    app = ThreadingHTTPServer(('0.0.0.0', args.app_port), functools.partial(_Quiet, directory=args.app))
    app.daemon_threads = True
    threading.Thread(target=app.serve_forever, daemon=True).start()

    print(f'Vineyard "{world.name}": {len(world.rows)} rows. GPS {args.gps}, LiDAR {args.lidar} at '
          f'({args.laser_x}, {args.laser_y}). Routes in {args.routes}')
    print(f'Control app: http://localhost:{args.app_port}   -> "Vineyard navigation"')
    print(f'Simulator:   http://localhost:{args.sim_port}   (the true vineyard; click = obstacle, Space = e-stop)')
    print('Ctrl+C to quit.')

    lid = sim.lidar
    last = {'scan': None, 'odom': None, 'gps': None}
    period = 0.02
    substeps = max(1, math.ceil(args.speed))
    dt = period * args.speed / substeps
    next_tick = time.monotonic()
    was, shown, cur = mode.state, 0, None
    try:
        while True:
            with lock:
                for _ in range(substeps):
                    sim.step(dt)
                    t = clock['t'] = sim.t
                    mode.on_estop(sim.estop, t)
                    if sim.last_odom and sim.last_odom[0] != last['odom']:
                        last['odom'] = sim.last_odom[0]
                        mode.on_odom(*sim.last_odom[1:], t)
                    g = sim.last_gps
                    if g and g['fix'] and g['t'] != last['gps']:
                        last['gps'] = g['t']
                        mode.on_gps(g['lat'], g['lon'], g['quality'], t)
                    if mode.check(t):
                        sim.set_cmd(0.0, 0.0, 'vineyard')
                    if sim.last_scan and sim.last_scan['t'] != last['scan']:
                        last['scan'] = sim.last_scan['t']
                        pts = scan_to_points(sim.last_scan['ranges'], lid.angle_min, lid.increment,
                                             lid.mount_x, mount_y=lid.mount_y)
                        before = mode.state
                        v, w = mode.on_scan(pts, t)
                        if mode.state == 'running' or before == 'running':
                            sim.set_cmd(v, w, 'vineyard')
                    if mode.state != was:
                        print(f'{t:7.1f} s  {mode.state.upper()}: {mode.message}')
                        was = mode.state
                    m = mode.runner.mission if mode.runner else None
                    if m is not cur:                     # a new route was started
                        cur, shown = m, 0
                    if m is not None:
                        for te, text in m.log[shown:]:
                            print(f'{te:7.1f} s    {text}')
                        shown = len(m.log)
            next_tick += period
            delay = next_tick - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_tick = time.monotonic()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
