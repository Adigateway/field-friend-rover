#!/usr/bin/env python3
"""
Watch the row follower drive the simulated rover, live in the viewer (laptop, no ROS).

  terminal 1:  cd Simulation/vineyard_sim && python3 -m vineyard_sim.standalone
  terminal 2:  cd Simulation/vineyard_nav && python3 -m vineyard_nav.follow_row

Put the rover at the start of an alley (it starts at one), run this, and it drives to the row
end and stops. Drive it off-centre with the keyboard first to see it recover. Click in the
alley to drop an obstacle: it slows down, stops in front of it, and drives on 2 s after you
remove it (Shift+click).
The viewer shows what the follower "sees": the two fitted row lines (green), the alley
centre (dashed), the pursuit point it steers towards, the stop zone (red) and the slow zone
(orange dashed) of its path, and the points it takes for an obstacle (red).

Ctrl+C stops the rover.
"""
import argparse
import json
import math
import time
import urllib.request

from vineyard_nav.row_detect import RowDetector, scan_to_points
from vineyard_nav.row_follow import RowFollower


def http(url, body=None):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(url, data=data, headers={'Content-Type': 'application/json'})
    with urllib.request.urlopen(req, timeout=2) as r:
        return json.loads(r.read())


def overlay(follower, pose):
    """Fitted lines in vineyard coordinates. Uses the simulator's pose only to DRAW them."""
    est = follower.estimate
    if est is None or est.seen == 'none':
        return {'lines': [], 'points': []}
    x0, y0, a = pose
    c, s = math.cos(a), math.sin(a)

    def world(x, y):
        return [x0 + c * x - s * y, y0 + s * x + c * y]

    def line(cc):
        return [world(-1.0, est.m * -1.0 + cc), world(5.0, est.m * 5.0 + cc)]
    lines = [
        {'points': line(est.c_left), 'color': 'route', 'width': 3 if est.n_left else 1},
        {'points': line(est.c_right), 'color': 'route', 'width': 3 if est.n_right else 1},
        {'points': line(est.centre), 'color': 'route', 'width': 1, 'dash': [4, 4]},
    ]
    # the rover's path strip: stop zone (red) and slow zone (orange)
    o = follower.obstacles.p
    hw, front = o['half_width'], o['front']

    def strip(x0, x1):
        xs = [x0 + (x1 - x0) * i / 8 for i in range(9)]
        lo = [world(x, min(est.m * x + est.centre, 0.0) - hw) for x in xs]
        hi = [world(x, max(est.m * x + est.centre, 0.0) + hw) for x in reversed(xs)]
        return lo + hi + lo[:1]
    blocked = follower.state in ('blocked', 'stuck')
    lines.append({'points': strip(front, front + o['stop_distance']), 'color': 'obstacle',
                  'width': 3 if blocked else 1})
    lines.append({'points': strip(front + o['stop_distance'], front + o['slow_distance']),
                  'color': 'route2', 'width': 1, 'dash': [3, 3]})
    points = [{'x': wx, 'y': wy, 'color': 'obstacle'}
              for wx, wy in (world(x, y) for x, y in follower.obstacles.points)]
    if follower.target:
        tx, ty = world(*follower.target)
        lines.append({'points': [world(0.0, 0.0), [tx, ty]], 'color': 'route2', 'width': 1})
        points.append({'x': tx, 'y': ty, 'color': 'route2', 'label': follower.state})
    return {'lines': lines, 'points': points}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--sim', default='http://localhost:8090')
    ap.add_argument('--speed', type=float, default=0.3)
    ap.add_argument('--lookahead', type=float, default=1.5)
    ap.add_argument('--width', type=float, default=2.2, help='alley width (m)')
    args = ap.parse_args()

    follower = RowFollower(RowDetector(alley_width=args.width), speed=args.speed, lookahead=args.lookahead)
    last_t, last_print, last_state = None, 0.0, None
    print('Following the row. Ctrl+C to stop.')
    try:
        while True:
            state = http(args.sim + '/state')
            scan = state.get('scan')
            if scan and scan['t'] != last_t:
                last_t = scan['t']
                pts = scan_to_points(scan['ranges'], scan['angle_min'], scan['increment'], scan['mount_x'])
                odom = state['odom']                  # what the real robot has too
                v, w = follower.step(pts, state['t'], (odom['x'], odom['y'], odom['yaw']))
                http(args.sim + '/cmd', {'v': v, 'w': w, 'source': 'row_follower'})
                http(args.sim + '/overlay/row_follower', overlay(follower, scan['pose']))
                changed = follower.state != last_state
                last_state = follower.state
                if time.monotonic() - last_print > 1.0 or changed:
                    last_print = time.monotonic()
                    st = follower.status()
                    print(f'{state["t"]:7.1f} s  {st["state"]:<9}  rows seen: {st.get("seen", "-"):<5} '
                          f'offset {st.get("offset", 0) * 100:+5.1f} cm  heading {st.get("heading_deg", 0):+5.1f}°  '
                          f'v {v:.2f} m/s  w {w:+.2f} rad/s'
                          + (f'  obstacle {st["obstacle_distance"]:.2f} m ahead' if 'obstacle_distance' in st else ''))
                if follower.state in ('row_end', 'lost', 'stuck'):
                    print({'row_end': 'Row end reached.', 'lost': 'Lost the rows, stopped.',
                           'stuck': 'Blocked too long, gave up.'}[follower.state])
                    break
            time.sleep(0.02)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            http(args.sim + '/cmd', {'v': 0, 'w': 0, 'source': 'row_follower'})
        except OSError:
            pass


if __name__ == '__main__':
    main()
