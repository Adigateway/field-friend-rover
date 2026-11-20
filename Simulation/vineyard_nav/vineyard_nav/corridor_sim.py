#!/usr/bin/env python3
"""
Try the indoor test mode on the laptop, in a simulated room (no ROS, no rover).

  cd Simulation/vineyard_nav
  PYTHONPATH=../vineyard_sim python3 -m vineyard_nav.corridor_sim                  (two rows of chairs)
  PYTHONPATH=../vineyard_sim python3 -m vineyard_nav.corridor_sim --layout obstacle
  layouts: chairs, one-side, wall, obstacle

  http://localhost:8095   the rover's page: what it sees, START / STOP  (the same page as on the rover)
  http://localhost:8090   the simulator: the true room from above. Click to drop an obstacle,
                          Shift+click removes one, Space = the rover's e-stop button

The rover is fed exactly like on the real one: a Livox Mid-70 scan (from the front right corner
by default, --laser-x / --laser-y), odometry and the e-stop. The page must stay open.
"""
import argparse
import math
import threading
import time

from vineyard_nav.corridor import CorridorRunner
from vineyard_nav.corridor_web import CorridorWeb
from vineyard_nav.row_detect import scan_to_points


def chairs(x0, x1, y, spacing=0.7):
    out, x = [], x0
    while x <= x1 + 1e-9:
        out.append((x, y, 0.22))
        x += spacing
    return out


LAYOUTS = {
    'chairs': lambda: (chairs(1.5, 7.8, 1.1) + chairs(1.5, 7.8, -1.1), []),
    'one-side': lambda: (chairs(1.5, 4.3, 1.1) + chairs(1.5, 8.5, -1.1), []),
    'wall': lambda: ([], [(-1.0, -0.8, 8.0, -0.8)]),
    'obstacle': lambda: (chairs(1.5, 9.0, 1.9) + chairs(1.5, 9.0, -1.9) + [(4.5, 0.5, 0.25)], []),  # 3.8 m
}


def main():
    from vineyard_sim.server import SimServer
    from vineyard_sim.sim import Simulation
    from vineyard_sim.world import Room

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--layout', choices=sorted(LAYOUTS), default='chairs')
    ap.add_argument('--laser-x', type=float, default=0.3, help='LiDAR ahead of the rover centre (m)')
    ap.add_argument('--laser-y', type=float, default=-0.3, help='LiDAR left of the centre (m, right < 0)')
    ap.add_argument('--width', type=float, default=0.7, help='rover width (m)')
    ap.add_argument('--length', type=float, default=1.0, help='rover length (m)')
    ap.add_argument('--port', type=int, default=8095, help='the rover page')
    ap.add_argument('--sim-port', type=int, default=8090, help='the simulator view')
    args = ap.parse_args()

    boxes, walls = LAYOUTS[args.layout]()
    outer = [(-2.0, -3.5, 12.0, -3.5), (-2.0, 3.5, 12.0, 3.5), (-2.0, -3.5, -2.0, 3.5), (12.0, -3.5, 12.0, 3.5)]
    world = Room(walls=outer + walls, boxes=boxes, name=f'room ({args.layout})')
    sim = Simulation(world, lidar='mid70', lidar_mount=(args.laser_x, args.laser_y), start=(0.0, 0.0, 0.0),
                     length=args.length, width=args.width)
    lock = threading.Lock()
    runner = CorridorRunner(rover_width=args.width, rover_length=args.length,
                            laser_x=args.laser_x, laser_y=args.laser_y)
    clock = {'t': 0.0}
    SimServer(sim, lock, port=args.sim_port).start()

    def stop_now():
        with lock:
            sim.set_cmd(0.0, 0.0, 'corridor')
    CorridorWeb(runner, lock, lambda: clock['t'], port=args.port, on_stop=stop_now,
                info={'laser': [args.laser_x, args.laser_y], 'fov_deg': 70.4,
                      'source': 'simulator'}).start()
    print(f'Rover page:  http://localhost:{args.port}   (START / STOP)')
    print(f'Simulator:   http://localhost:{args.sim_port}   (the true room; Space = e-stop)')
    print('Ctrl+C to quit.')

    lid = sim.lidar
    last_scan = last_odom = None
    dt, period = 0.02, 0.02
    next_tick = time.monotonic()
    was = runner.state
    try:
        while True:
            with lock:
                sim.step(dt)
                t = clock['t'] = sim.t
                runner.on_estop(sim.estop, t)
                if sim.last_odom and sim.last_odom[0] != last_odom:
                    last_odom = sim.last_odom[0]
                    runner.on_odom(*sim.last_odom[1:], t)
                if runner.check(t):
                    sim.set_cmd(0.0, 0.0, 'corridor')
                if sim.last_scan and sim.last_scan['t'] != last_scan:
                    last_scan = sim.last_scan['t']
                    pts = scan_to_points(sim.last_scan['ranges'], lid.angle_min, lid.increment,
                                         lid.mount_x, mount_y=lid.mount_y)
                    v, w = runner.on_scan(pts, t)
                    if runner.state == 'running' or was == 'running':
                        sim.set_cmd(v, w, 'corridor')
                if runner.state != was:
                    print(f'{t:7.1f} s  {runner.state.upper()}' + (f': {runner.reason}' if runner.reason else ''))
                    was = runner.state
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
