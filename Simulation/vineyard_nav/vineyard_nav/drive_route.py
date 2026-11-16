#!/usr/bin/env python3
"""
Watch the rover drive the route through the simulated vineyard: alley, headland turn, next
alley, ... (laptop, no ROS).

  terminal 1:  cd Simulation/vineyard_sim && python3 -m vineyard_sim.standalone
  terminal 2:  cd Simulation/vineyard_nav && python3 -m vineyard_nav.drive_route            (all alleys)
               cd Simulation/vineyard_nav && python3 -m vineyard_nav.drive_route --alleys 2

When the rover is blocked in an alley, the viewer asks you: go around (A*, the planned path
is drawn dashed), skip the alley, or wait. Try an obstacle near the edge of an alley (A*
finds a way past) and one in the middle (no way past: skip).

It runs the same MissionRunner as the ROS node and uses only what the real rover has: the
raw odometry, the GPS fixes, the LiDAR scan and the e-stop (Space in the viewer pauses it;
press Space again to release and it continues). The route is planned from the vineyard file
and the first GPS fix. The viewer shows the route (green), the current mode next to the
rover, the planned headland path (orange) and the row lines the rover sees.

Drop obstacles in the headland or the alleys (click) to see it plan around them or wait.
Ctrl+C stops the rover.
"""
import argparse
import json
import math
import time
import urllib.request

from vineyard_nav.route import to_overlay
from vineyard_nav.row_detect import scan_to_points
from vineyard_nav.runner import MissionRunner


def http(url, body=None):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(url, data=data, headers={'Content-Type': 'application/json'})
    with urllib.request.urlopen(req, timeout=2) as r:
        return json.loads(r.read())


def mode_label(runner):
    label = _mode(runner)
    if runner.state == 'running' and runner.sensor_problem:
        label += ' · STOPPED: ' + runner.sensor_problem
    for w in runner.warnings(runner.t):
        label += ' · ' + w
    return label


def _mode(runner):
    m = runner.mission
    if runner.state == 'paused' and runner.sensor_problem:
        return 'PAUSED: ' + runner.sensor_problem
    if runner.state != 'running' or m is None:
        return runner.state.upper() + (f' ({runner.pause_reason})' if runner.state == 'paused' else '')
    n = len(m.legs)
    alley = m.legs[min(m.leg_i, n - 1)]['alley']
    if m.question:
        return f'ALLEY {alley} · BLOCKED · waiting for your answer'
    if m.phase == 'alley':
        return f'ALLEY {alley} ({m.leg_i + 1}/{n}) · {m.follower.state}'
    if m.phase == 'turn':
        return f'TURN → alley {m.legs[m.leg_i + 1]["alley"]} (A*) · {m.turn.state}'
    if m.phase == 'approach':
        return f'TO ALLEY {alley} (A*) · {m.turn.state}'
    if m.phase == 'detour':
        return f'ALLEY {alley} · GOING AROUND (A*) · {m.turn.state}'
    if m.phase == 'exit':
        return f'ALLEY {alley} · SKIPPING: driving back out'
    return m.phase.upper()


def overlay(runner, scan_pose):
    mission = runner.mission
    out = {'lines': [], 'points': []}
    if mission is None:
        out['points'].append({'x': scan_pose[0], 'y': scan_pose[1], 'color': 'text',
                              'label': '  ' + mode_label(runner)})
        return out
    if runner.state == 'paused' and runner.sensor_problem:
        out['question'] = {'text': f'Paused: {runner.sensor_problem}. Fix it (Faults panel: back to OK), '
                                   'then resume.', 'options': ['resume']}
    elif runner.state == 'failed':
        out['question'] = {'text': f'Stopped: {mission.reason}. Fix the cause, then retry.',
                           'options': ['resume']}
    elif mission.question:
        out['question'] = {'text': mission.question['text'], 'options': mission.question['options']}
        if mission.question['path']:
            out['lines'].append({'points': [list(p) for p in mission.question['path']], 'color': 'route2',
                                 'width': 3, 'dash': [6, 4], 'arrow': True})
    if mission.phase in ('turn', 'approach', 'detour') and mission.turn.path:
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
    out['points'].append({'x': scan_pose[0], 'y': scan_pose[1], 'color': 'text', 'label': '  ' + mode_label(runner)})
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--sim', default='http://localhost:8090')
    ap.add_argument('--alleys', type=int, help='only the first N alleys')
    ap.add_argument('--outer', action='store_true', help='also the lanes outside the first/last row')
    args = ap.parse_args()

    spec = http(args.sim + '/spec')
    runner = MissionRunner(spec, alleys=args.alleys, include_outer=args.outer)
    runner.start()
    print('Mission started, waiting for GPS. Ctrl+C to stop.')
    last_scan = last_gps = last_odom = pose = None
    last_overlay = -1.0
    last_op = http(args.sim + '/state').get('operator', {}).get('id', 0)
    shown, shown_route, last_label = 0, False, None
    try:
        while runner.state not in ('done', 'stopped'):     # failed: waits for Retry in the viewer
            state = http(args.sim + '/state')
            t = state['t']
            o = state.get('odom_raw')
            if o and o['t'] != last_odom:                   # only new /odom messages
                last_odom = o['t']
                runner.on_odom(o['x'], o['y'], o['yaw'], t)
            if runner.check_sensors(t):                     # no LiDAR: stand still
                http(args.sim + '/cmd', {'v': 0, 'w': 0, 'source': 'mission'})
            runner.on_estop(state['estop'], t)
            op = state.get('operator')
            if op and op['id'] != last_op:                 # a button in the viewer was clicked
                last_op = op['id']
                ok, msg = runner.resume() if op['answer'] == 'resume' else runner.answer(op['answer'])
                print(f'{t:7.1f} s  operator: {op["answer"]} -> {msg}')
            if runner.state == 'paused' and runner.pause_reason == 'e-stop' and not state['estop']:
                runner.resume()                       # in the demo: releasing Space continues
            g = state.get('gps')
            if g and g.get('fix') and g['t'] != last_gps:
                last_gps = g['t']
                runner.on_gps(g['lat'], g['lon'], g['quality'] == 'rtk_fixed', t)
            if runner.route and not shown_route:
                http(args.sim + '/overlay/route', to_overlay(runner.route))
                print(f'Route: {len(runner.mission.legs)} alleys')
                shown_route = True
            scan = state.get('scan')
            if scan and scan['t'] != last_scan:
                last_scan = scan['t']
                pts = scan_to_points(scan['ranges'], scan['angle_min'], scan['increment'], scan['mount_x'])
                v, w = runner.on_scan(pts, t)
                http(args.sim + '/cmd', {'v': v, 'w': w, 'source': 'mission'})
                pose = scan['pose']
                label = mode_label(runner)
                if label.split(' ·')[0] != (last_label or '').split(' ·')[0] or 'blocked' in label and label != last_label:
                    print(f'{t:7.1f} s  mode: {label}')
                last_label = label
                if runner.mission:
                    for te, text in runner.mission.log[shown:]:
                        print(f'{te:7.1f} s    {text}')
                    shown = len(runner.mission.log)
            if t - last_overlay > 0.25:                    # also while no scans come in
                last_overlay = t
                tr = state['truth']
                http(args.sim + '/overlay/mission', overlay(runner, pose or (tr['x'], tr['y'], tr['yaw'])))
            time.sleep(0.02)
        print('Finished.' if runner.state == 'done' else f'Stopped: {runner.state} {runner.mission.reason if runner.mission else ""}')
    except KeyboardInterrupt:
        pass
    finally:
        try:
            http(args.sim + '/cmd', {'v': 0, 'w': 0, 'source': 'mission'})
        except OSError:
            pass


if __name__ == '__main__':
    main()
