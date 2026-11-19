#!/usr/bin/env python3
"""
Run the simulator without ROS (e.g. on a laptop), with the browser viewer.

  python3 -m vineyard_sim.standalone                        (from Simulation/vineyard_sim)
  python3 -m vineyard_sim.standalone --rows 10 --length 60 --gps single
  python3 -m vineyard_sim.standalone --vineyard my_vineyard.json --speed 4

Then open http://localhost:8090 and drive with the arrow keys / WASD.
"""
import argparse
import math
import threading
import time

from vineyard_sim.server import SimServer
from vineyard_sim.sim import Simulation
from vineyard_sim.world import Vineyard, generate_spec, load_spec


def add_world_args(ap):
    ap.add_argument('--vineyard', help='vineyard JSON file (default: generate one)')
    ap.add_argument('--rows', type=int, default=8)
    ap.add_argument('--length', type=float, default=40.0, help='row length, m')
    ap.add_argument('--row-spacing', type=float, default=2.2, help='m between vine rows')
    ap.add_argument('--heading', type=float, default=0.0, help='row direction A→B, deg from north')
    ap.add_argument('--seed', type=int, default=1)


def build_world(args):
    spec = load_spec(args.vineyard) if args.vineyard else generate_spec(
        rows=args.rows, length=args.length, row_spacing=args.row_spacing, heading=args.heading)
    return Vineyard(spec, seed=args.seed)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    add_world_args(ap)
    ap.add_argument('--gps', choices=('rtk', 'single'), default='rtk')
    ap.add_argument('--lidar', choices=('360', 'mid70'), default='360',
                    help='360 = 2D all-round LiDAR, mid70 = Livox Mid-70 (70° cone ahead)')
    ap.add_argument('--port', type=int, default=8090)
    ap.add_argument('--rate', type=float, default=50.0, help='simulation steps per second')
    ap.add_argument('--speed', type=float, default=1.0, help='faster than real time, e.g. 4')
    args = ap.parse_args()

    world = build_world(args)
    sim = Simulation(world, seed=args.seed, gps_mode=args.gps, lidar=args.lidar)
    lock = threading.Lock()
    SimServer(sim, lock, port=args.port).start()
    print(f'Vineyard "{world.name}": {len(world.rows)} rows, '
          f'{sum(1 for o in world.objects if o)} objects. GPS mode: {args.gps}')
    print(f'Viewer: http://localhost:{args.port}   (Ctrl+C to stop)')

    period = 1.0 / args.rate
    substeps = max(1, math.ceil(args.speed))
    dt = period * args.speed / substeps
    next_tick = time.monotonic()
    try:
        while True:
            with lock:
                for _ in range(substeps):
                    sim.step(dt)
            next_tick += period
            delay = next_tick - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_tick = time.monotonic()     # running behind: don't try to catch up
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
