#!/usr/bin/env python3
"""
Watch the rover drive the route through the simulated vineyard: alley, headland turn, next
alley, ... (laptop, no ROS).

  terminal 1:  cd Simulation/vineyard_sim && python3 -m vineyard_sim.standalone
  terminal 2:  cd Simulation/vineyard_nav && python3 -m vineyard_nav.drive_route            (all alleys)
               cd Simulation/vineyard_nav && python3 -m vineyard_nav.drive_route --alleys 2

It uses only what the real rover has: the raw odometry, the GPS fixes and the LiDAR scan.
The route is planned from the vineyard file and the first GPS fix. The viewer shows the
route (green), the planned headland path (orange) and the row lines the rover sees.

Drop obstacles in the headland or the alleys (click) to see it plan around them or wait.
Ctrl+C stops the rover.
"""
import argparse
import json
import math
import time
import urllib.request

from vineyard_nav.geo import to_local
from vineyard_nav.mission import Mission
from vineyard_nav.route import plan_route, to_overlay
from vineyard_nav.row_detect import scan_to_points


def http(url, body=None):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(url, data=data, headers={'Content-Type': 'application/json'})
    with urllib.request.urlopen(req, timeout=2) as r:
        return json.loads(r.read())


def overlay(mission, scan_pose):
    out = {'lines': [], 'points': []}
    if mission.phase == 'turn' and mission.turn.path:
        out['lines'].append({'points': [list(p) for p in mission.turn.path], 'color': 'route2',
                             'width': 3, 'arrow': True})
        g = mission.turn.goal
        out['points'].append({'x': g[0], 'y': g[1], 'color': 'route2', 'label': mission.turn.state})
    elif mission.phase == 'alley' and mission.follower.estimate is not None:
        est = mission.follower.estimate
        x0, y0, a = scan_pose          # the simulator's pose, only to DRAW what the rover sees
        c, s = math.cos(a), math.sin(a)

        def world(x, y):
            return [x0 + c * x - s * y, y0 + s * x + c * y]
        for cc in (est.c_left, est.c_right):
            out['lines'].append({'points': [world(-1.0, est.m * -1.0 + cc), world(5.0, est.m * 5.0 + cc)],
                                 'color': 'route', 'width': 2})
        for x, y in mission.follower.obstacles.points:
            wx, wy = world(x, y)
            out['points'].append({'x': wx, 'y': wy, 'color': 'obstacle'})
    p = mission.est.pose()
    if p and mission.est.has_position:
        out['points'].append({'x': p[0], 'y': p[1], 'color': 'odom', 'label': 'estimate'})
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--sim', default='http://localhost:8090')
    ap.add_argument('--alleys', type=int, help='only the first N alleys')
    ap.add_argument('--outer', action='store_true', help='also the lanes outside the first/last row')
    args = ap.parse_args()

    spec = http(args.sim + '/spec')
    state = http(args.sim + '/state')
    while not (state.get('gps') and state['gps'].get('fix')):
        time.sleep(0.2)
        state = http(args.sim + '/state')
    start = to_local(state['gps']['lat'], state['gps']['lon'], spec['origin']['lat'], spec['origin']['lon'])
    route = plan_route(spec, start=start, include_outer=args.outer)
    mission = Mission(spec, route, alleys=args.alleys)
    http(args.sim + '/overlay/route', to_overlay(route))
    print(f'Route: {len(mission.legs)} alleys. Ctrl+C to stop.')

    last_scan = last_gps = None
    shown = 0
    try:
        while mission.phase not in ('done', 'failed'):
            state = http(args.sim + '/state')
            o = state['odom_raw']
            mission.on_odom(o['x'], o['y'], o['yaw'])
            g = state.get('gps')
            if g and g.get('fix') and g['t'] != last_gps:
                last_gps = g['t']
                mission.on_gps(g['lat'], g['lon'], rtk=g['quality'] != 'single')
            scan = state.get('scan')
            if scan and scan['t'] != last_scan:
                last_scan = scan['t']
                pts = scan_to_points(scan['ranges'], scan['angle_min'], scan['increment'], scan['mount_x'])
                v, w = mission.on_scan(pts, state['t'])
                http(args.sim + '/cmd', {'v': v, 'w': w, 'source': 'mission'})
                http(args.sim + '/overlay/mission', overlay(mission, scan['pose']))
                for t, text in mission.log[shown:]:
                    print(f'{t:7.1f} s  {text}')
                shown = len(mission.log)
            time.sleep(0.02)
        print('Finished.' if mission.phase == 'done' else f'Stopped: {mission.reason}')
    except KeyboardInterrupt:
        pass
    finally:
        try:
            http(args.sim + '/cmd', {'v': 0, 'w': 0, 'source': 'mission'})
        except OSError:
            pass


if __name__ == '__main__':
    main()
