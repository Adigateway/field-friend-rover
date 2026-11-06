#!/usr/bin/env python3
"""
Score the row follower in the simulator, much faster than real time (laptop only: needs
vineyard_sim next to this package).

  cd Simulation/vineyard_nav
  PYTHONPATH=../vineyard_sim python3 -m vineyard_nav.evaluate
  PYTHONPATH=../vineyard_sim python3 -m vineyard_nav.evaluate --runs 20 --offset 0.4 --angle 10 --lookahead 1.2

Each run drives one alley from 3 m before the row start until the follower reports the row
end. The simulator knows the true position, so it can measure what the robot itself can't:
how far from the alley centre it really was.
"""
import argparse
import math
import random

from vineyard_nav.row_detect import RowDetector, scan_to_points
from vineyard_nav.row_follow import RowFollower


def alley_frame(world, k):
    """Alley k (0-based) between rows k and k+1: (centre start, unit direction, length)."""
    a, b = world.rows[k], world.rows[k + 1]
    ax, ay = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
    bx, by = (a[2] + b[2]) / 2, (a[3] + b[3]) / 2
    length = math.hypot(bx - ax, by - ay)
    return (ax, ay), ((bx - ax) / length, (by - ay) / length), length


def run_alley(sim, follower, alley=0, max_time=400.0, dt=0.02,
              stop_states=('row_end', 'lost', 'stuck'), on_scan=None):
    """Drive until the follower reaches one of stop_states. on_scan(sim, follower) is called
    after every scan (e.g. to remove an obstacle after a while)."""
    (ax, ay), (ux, uy), length = alley_frame(sim.world, alley)
    lidar = sim.lidar
    last_scan_t = None
    errors, states = [], {}
    while sim.t < max_time:
        sim.step(dt)
        if sim.last_scan and sim.last_scan['t'] != last_scan_t:
            last_scan_t = sim.last_scan['t']
            pts = scan_to_points(sim.last_scan['ranges'], lidar.angle_min, lidar.increment, lidar.mount_x)
            v, w = follower.step(pts, sim.t, (sim.odom.x, sim.odom.y, sim.odom.yaw))
            sim.set_cmd(v, w, 'row_follower')
            states[follower.state] = states.get(follower.state, 0) + 1
            if on_scan:
                on_scan(sim, follower)
            if follower.state in stop_states:
                break
        s = (sim.x - ax) * ux + (sim.y - ay) * uy             # along the alley
        if 0.0 <= s <= length:
            errors.append(-(sim.x - ax) * uy + (sim.y - ay) * ux)   # sideways, + = left
    along = (sim.x - ax) * ux + (sim.y - ay) * uy
    return {
        'end_state': follower.state,
        'completed': along >= length - 0.5,
        'along_end': round(along - length, 2),       # m past the row end where it stopped
        'max_error': round(max((abs(e) for e in errors), default=float('nan')), 3),
        'rms_error': round(math.sqrt(sum(e * e for e in errors) / len(errors)), 3) if errors else float('nan'),
        'collisions': sim.collisions,
        'time': round(sim.t, 1),
        'states': states,
    }


def make_sim(seed, rows=4, length=40.0, gps='rtk', offset=0.0, angle=0.0, layout=None):
    from vineyard_sim.sim import Simulation, default_start
    from vineyard_sim.world import Vineyard, generate_spec
    spec = generate_spec(rows=rows, length=length, heading=random.Random(seed).uniform(0, 360))
    if layout:
        spec['layout'] = layout
    world = Vineyard(spec, seed=seed)
    x, y, yaw = default_start(world)
    # sideways offset (+ = left) and heading error at the start
    x, y = x - offset * math.sin(yaw), y + offset * math.cos(yaw)
    return Simulation(world, seed=seed, gps_mode=gps, start=(x, y, yaw + math.radians(angle)))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--runs', type=int, default=10)
    ap.add_argument('--offset', type=float, default=0.0, help='start this far left of centre (m)')
    ap.add_argument('--angle', type=float, default=0.0, help='start heading error (deg, + = left)')
    ap.add_argument('--length', type=float, default=40.0)
    ap.add_argument('--speed', type=float, default=0.3)
    ap.add_argument('--lookahead', type=float, default=1.5)
    ap.add_argument('--missing', type=float, help='share of missing vines (default 0.05)')
    ap.add_argument('--leaves', type=float, help='leaf clusters per metre (default 8)')
    args = ap.parse_args()
    layout = {}
    if args.missing is not None:
        layout['missing_vine_prob'] = args.missing
    if args.leaves is not None:
        layout['leaves_per_metre'] = args.leaves

    results = []
    for seed in range(1, args.runs + 1):
        sim = make_sim(seed, length=args.length, offset=args.offset, angle=args.angle, layout=layout)
        follower = RowFollower(RowDetector(), speed=args.speed, lookahead=args.lookahead)
        r = run_alley(sim, follower)
        results.append(r)
        print(f'seed {seed:>3}: {r["end_state"]:<8} max {r["max_error"] * 100:5.1f} cm  '
              f'rms {r["rms_error"] * 100:4.1f} cm  collisions {r["collisions"]}  '
              f'stopped {r["along_end"]:+.1f} m from row end  {r["time"]:.0f} s')
    ok = sum(1 for r in results if r['completed'] and r['collisions'] == 0)
    print(f'\n{ok}/{len(results)} alleys driven to the end without touching anything; '
          f'worst {max(r["max_error"] for r in results) * 100:.1f} cm, '
          f'mean rms {sum(r["rms_error"] for r in results) / len(results) * 100:.1f} cm from the centre')


if __name__ == '__main__':
    main()
