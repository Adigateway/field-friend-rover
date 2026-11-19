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

from vineyard_nav.route import alley_position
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


def run_two_alleys(sim, obstacle=None, max_time=900.0, dt=0.02, alleys=2, follower_kw=None, turn_kw=None):
    """Drive the first `alleys` alleys of the route (alley -> turn -> alley ...) with the
    Mission, using only what the real rover has: raw odometry, GPS fixes and the LiDAR.
    The simulator's true pose is only used for scoring.
    obstacle: (out, r): an obstacle of radius r halfway between the end of alley 1 and the
    start of alley 2, moved `out` m further out into the headland."""
    from vineyard_nav.mission import Mission
    from vineyard_nav.route import plan_route

    world = sim.world
    route = plan_route(world.spec, start=(sim.x, sim.y))
    mission = Mission(world.spec, route, follower_kw, turn_kw, alleys=alleys)
    legs = mission.legs
    sim.on_gps = lambda lat, lon, q: mission.on_gps(lat, lon, rtk=q == 'rtk_fixed')
    if obstacle:
        a, b, g = legs[0]['from'], legs[0]['to'], legs[1]['from']
        L = math.hypot(b['x'] - a['x'], b['y'] - a['y'])
        ux, uy = (b['x'] - a['x']) / L, (b['y'] - a['y']) / L
        mx, my = (b['x'] + g['x']) / 2, (b['y'] + g['y']) / 2
        sim.world.add(mx + obstacle[0] * ux, my + obstacle[0] * uy, obstacle[1], 'obstacle')

    lidar = sim.lidar
    last_scan_t = None
    result = {'phases': [], 'turn_time': None, 'pose_error_at_turn_end': None}
    phase, t_phase = mission.phase, sim.t
    alley_errors = []
    while sim.t < max_time and mission.phase not in ('done', 'failed'):
        sim.step(dt)
        mission.on_odom(sim.odom.x, sim.odom.y, sim.odom.yaw)
        if mission.phase == 'alley' and mission.leg_i >= 1:      # score alleys after a turn
            along, lateral, row_len = alley_position(legs[mission.leg_i], sim.x, sim.y)
            if 2.0 <= along <= row_len - 2.0:
                alley_errors.append(abs(lateral))
        if not sim.last_scan or sim.last_scan['t'] == last_scan_t:
            continue
        last_scan_t = sim.last_scan['t']
        pts = scan_to_points(sim.last_scan['ranges'], lidar.angle_min, lidar.increment, lidar.mount_x)
        turn = mission.turn
        v, w = mission.on_scan(pts, sim.t)
        sim.set_cmd(v, w, 'mission')
        if mission.phase != phase:                               # a phase ended
            if phase == 'alley':
                state = mission.follower.state if mission.phase != 'failed' or not mission.reason \
                    else mission.reason.split(': ')[-1]
                result['phases'].append((f'alley {mission.leg_i + 1 - (mission.phase == "alley")}',
                                         'row_end' if mission.phase in ('turn', 'done') else state,
                                         round(sim.t - t_phase, 1)))
            elif phase == 'turn':
                result['phases'].append(('turn', turn.state, round(sim.t - t_phase, 1)))
                result['turn_time'] = round(sim.t - t_phase, 1)
                ex, ey, eyaw = mission.est.pose()
                result['pose_error_at_turn_end'] = (round(math.hypot(ex - sim.x, ey - sim.y), 3),
                                                    round(math.degrees(abs(math.atan2(math.sin(eyaw - sim.yaw), math.cos(eyaw - sim.yaw)))), 1))
                result['heading_error_at_turn_end'] = round(math.degrees(abs(math.atan2(
                    math.sin(sim.yaw - turn.goal_yaw), math.cos(sim.yaw - turn.goal_yaw)))), 1)
                result['align_source'] = turn.align_source
            phase, t_phase = mission.phase, sim.t
    result['completed'] = mission.phase == 'done'
    result['events'] = mission.log
    result['collisions'] = sim.collisions
    result['last_collision'] = sim.last_collision
    result['alley2_max_error'] = round(max(alley_errors), 3) if alley_errors else None
    result['time'] = round(sim.t, 1)
    return result


def run_mission(sim, alleys=None, include_outer=False, max_time=4000.0, dt=0.02, on_tick=None, detour='ask'):
    """The whole route through the MissionRunner (what the ROS node runs), fed only with what the
    real rover has: raw odometry, GPS fixes (RTK or not), the LiDAR and the e-stop.
    on_tick(sim, runner) is called every scan, e.g. to drop obstacles or press the e-stop.
    Returns the mode sequence, collisions and how well it stayed centred in the alleys."""
    from vineyard_nav.runner import MissionRunner
    runner = MissionRunner(sim.world.spec, alleys=alleys, include_outer=include_outer, detour=detour)
    runner.start()
    sim.on_gps = lambda lat, lon, q: runner.on_gps(lat, lon, q == 'rtk_fixed', sim.t)
    runner._eval = {'modes': [], 'worst': 0.0}
    return _drive(sim, runner, max_time, dt, on_tick)


def continue_mission(sim, runner, max_time=4000.0, dt=0.02, on_tick=None):
    """resume() a failed or paused mission (as the operator would) and drive on."""
    runner.resume()
    return _drive(sim, runner, max_time, dt, on_tick)


def _drive(sim, runner, max_time, dt, on_tick):
    lidar = sim.lidar
    last_scan_t = None
    ev = runner._eval
    modes = ev['modes']            # sequence of mission phases, e.g. alley, turn, alley, ...
    t_end = sim.t + max_time
    last_odom = None
    while sim.t < t_end and runner.state not in ('done', 'failed', 'stopped'):
        sim.step(dt)
        if sim.last_odom and sim.last_odom[0] != last_odom:     # only /odom messages that went out
            last_odom = sim.last_odom[0]
            runner.on_odom(*sim.last_odom[1:], sim.t)
        if runner.check_sensors(sim.t):
            sim.set_cmd(0.0, 0.0, 'mission')
        runner.on_estop(sim.estop, sim.t)
        m = runner.mission
        if m and m.phase == 'alley':
            along, lateral, row_len = alley_position(m.legs[m.leg_i], sim.x, sim.y)
            if 2.0 <= along <= row_len - 2.0 and m.follower.state == 'following':
                ev['worst'] = max(ev['worst'], abs(lateral))
        if not sim.last_scan or sim.last_scan['t'] == last_scan_t:
            continue
        last_scan_t = sim.last_scan['t']
        pts = scan_to_points(sim.last_scan['ranges'], lidar.angle_min, lidar.increment, lidar.mount_x)
        v, w = runner.on_scan(pts, sim.t)
        sim.set_cmd(v, w, 'mission')
        if m and (not modes or modes[-1] != m.phase):
            modes.append(m.phase)
        if on_tick:
            on_tick(sim, runner)
    m = runner.mission
    clean = []                     # without the 'failed' + retry hiccups
    for x in modes:
        if x != 'failed' and (not clean or clean[-1] != x):
            clean.append(x)
    return {
        'state': runner.state,
        'modes': clean,
        'raw_modes': list(modes),
        'alleys_done': m.alleys_done if m else 0,
        'alleys': len(m.legs) if m else None,
        'collisions': sim.collisions,
        'last_collision': sim.last_collision,
        'worst_alley_error': round(ev['worst'], 3),
        'time': round(sim.t, 1),
        'distance': round(sim.distance, 1),
        'events': m.log if m else [],
        'reason': m.reason if m else None,
        'runner': runner,
    }


def expected_modes(n_alleys, approach=False):
    """alley, turn, alley, turn, ..., alley, done (with calibrate/approach first if needed).
    'start' never shows: it is decided on the first scan."""
    seq = ['calibrate', 'approach'] if approach else []
    for i in range(n_alleys):
        seq.append('alley')
        if i + 1 < n_alleys:
            seq.append('turn')
    return seq + ['done']


def make_sim(seed, rows=4, length=40.0, gps='rtk', offset=0.0, angle=0.0, layout=None, lidar=None):
    """lidar: '360' or 'mid70' (Livox Mid-70). Default from $VINEYARD_LIDAR, else '360', so
    the whole test suite can run with either: VINEYARD_LIDAR=mid70 python3 -m unittest ..."""
    import os
    lidar = lidar or os.environ.get('VINEYARD_LIDAR', '360')
    from vineyard_sim.sim import Simulation, default_start
    from vineyard_sim.world import Vineyard, generate_spec
    spec = generate_spec(rows=rows, length=length, heading=random.Random(seed).uniform(0, 360))
    if layout:
        spec['layout'] = layout
    world = Vineyard(spec, seed=seed)
    x, y, yaw = default_start(world)
    # sideways offset (+ = left) and heading error at the start
    x, y = x - offset * math.sin(yaw), y + offset * math.cos(yaw)
    return Simulation(world, seed=seed, gps_mode=gps, start=(x, y, yaw + math.radians(angle)), lidar=lidar)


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
