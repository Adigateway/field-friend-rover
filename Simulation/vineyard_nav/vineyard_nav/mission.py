"""
Step 6: driving the whole route: switching between the modes until every alley is done
(no ROS in here; mission_node.py and the simulator tools wrap it).

    start ──► calibrate ──► approach ─┐        (only when not already in front of alley 1)
      │                               ▼
      └──────────────────────────► ALLEY ──row end──► TURN ──lined up──► ALLEY ──► ... ──► done
                                     │                  │
                                   failed ◄─────────────┘   (retry() continues from there)

  start      wait for a GPS position; if the rover already looks down alley 1 go to 'alley',
             otherwise 'calibrate'
  calibrate  drive straight (slowly, stopping for anything in front) until the GPS track
             gives the heading; if blocked, turn on the spot and try another direction
  approach   A* to the entry of the current alley (headland.py), line up with its rows
  alley      follow the centre line (row_follow.py), slow/stop for obstacles (obstacle.py).
             Row end: seen by the LiDAR, or the position is 0.8 m past the row ends.
             Blocked for `reapproach_after` s while still in front of the rows (e.g. it came out
             of a turn off to one side, with an end post or anchor ahead): back to 'approach'
             to reach the alley entry again with A*
  turn       A* through the headland to the next alley's entry, line up with its rows
  (no rows)  in an alley without rows in view (a gap, or no vineyard at all: a parking lot), it
             drives along the alley's line by the pose estimate (GPS + odometry) instead of
             giving up, with the same obstacle stop, until the rows are back or the alley ends
  detour     blocked in an alley: A* around the obstacle inside the alley (tight margins),
             back onto the centre line behind it, then 'alley' again
  exit       skipping a blocked alley: turn round on the spot and follow the rows back out;
             the remaining alleys are re-ordered from there and the skipped one is tried again
             at the end (if it's still blocked then, it's left out and reported)

When blocked in an alley for `ask_after` s, it plans a detour with A* and (detour='ask', the
default) asks the operator: 'detour' if a path was found, 'skip' the alley, or 'wait'. The
question is in status(); answer with answer('detour' | 'skip' | 'wait'). If the obstacle goes
away meanwhile, the question is dropped and it simply drives on. detour='auto' decides by
itself (go around if possible, else skip), detour='off' only waits (step 4 behaviour).
  done       every alley driven
  failed     lost the rows / blocked too long / no way through the headland. retry() picks
             up the same alley or turn again (e.g. after a person cleared the way)

Feed it the sensors; on_scan returns the (v, w) command:
    m = Mission(vineyard_spec, route)
    m.on_odom(x, y, yaw); m.on_gps(lat, lon, rtk); v, w = m.on_scan(points, t)
"""
import math
from collections import deque

from vineyard_nav.geo import wrap
from vineyard_nav.headland import HeadlandTurn
from vineyard_nav.localization import PoseEstimator
from vineyard_nav.route import alley_position, reorder_legs, reverse_leg
from vineyard_nav.row_detect import RowDetector
from vineyard_nav.row_follow import RowFollower
from vineyard_nav.vineyard_file import rows_local

CALIBRATE = {
    'speed': 0.2,           # m/s
    'bubble': 0.8,          # m ahead of the front that must be free
    'front': 0.5,
    'half_width': 0.4,
    'dodge_angle': 60.0,    # deg to turn when the way ahead is blocked
    'max_distance': 15.0,   # m of driving before giving up
}

# A* inside an alley: tight margins (rover half width 0.3 m + 10 cm), slow
DETOUR = {
    'hard_radius': 0.4, 'soft_radius': 0.7, 'smooth_clearance': 0.42, 'half_width': 0.3,
    'bubble': 0.3, 'speed': 0.15, 'margin': 2.0, 'unstick_after': 3.0, 'give_up_after': 20.0,
}
OBSTACLE_DEPTH = 0.6    # m: assumed depth of an obstacle (the LiDAR only sees its front)

# no rows in view: follow the alley's line by the pose estimate (pure pursuit)
GPS_LANE = {'speed': 0.25, 'lookahead': 1.5, 'max_w': 0.5, 'pivot_angle': 45.0, 'turn_rate': 0.4}


class Mission:
    def __init__(self, spec, route, follower_kw=None, turn_kw=None, alleys=None, reapproach_after=4.0,
                 detour='ask', ask_after=2.0):
        """alleys: drive only the first N alleys of the route (None = all)."""
        self.route = route
        self.legs = [leg for leg in route['legs'] if leg['type'] == 'alley']
        if alleys is not None:
            self.legs = self.legs[:alleys]
        self.headland_offset = route['settings']['headland_offset']
        self.rows = [r[1:] for r in rows_local(spec)]
        self.est = PoseEstimator(spec['origin']['lat'], spec['origin']['lon'])
        self.follower = RowFollower(RowDetector(), **(follower_kw or {}))
        self.follower_give_up = self.follower.p['give_up_after']
        self.turn_kw = turn_kw or {}
        self.reapproach_after = reapproach_after
        self.detour_mode = detour
        self.ask_after = ask_after
        self.question = None          # pending operator question, see status()
        self.no_ask_until = -1e9
        self.recent = deque()         # (t, LiDAR points in vineyard metres), last few seconds in the alley
        self.skips = {}               # alley id -> times skipped
        self.skipped = []             # alleys given up for good (blocked twice)
        self.exit_leg = None
        self.turn = None
        self.leg_i = 0
        self.phase = 'start'
        self.failed_phase = None
        self.reason = None
        self.log = []                 # (t, event)
        self.t = 0.0
        self.odom = None
        self.distance = 0.0           # m driven (odometry)
        self.alleys_done = 0
        self.rows_both_scans = 0      # scans with both rows seen, in the current alley
        self._cal = None

    # ── sensors ───────────────────────────────────────────────────────────────
    def on_odom(self, x, y, yaw):
        if self.odom is not None:
            self.distance += math.hypot(x - self.odom[0], y - self.odom[1])
        self.odom = (x, y, yaw)
        self.est.update_odom(x, y, yaw)

    def on_gps(self, lat, lon, rtk=True):
        self.est.update_gps(lat, lon, rtk)

    def on_scan(self, points, t):
        self.t = t
        handler = {'start': self._start, 'calibrate': self._calibrate, 'approach': self._turn,
                   'alley': self._alley, 'turn': self._turn, 'detour': self._detour,
                   'exit': self._exit}.get(self.phase)
        return handler(points, t) if handler else (0.0, 0.0)

    # ── helpers ───────────────────────────────────────────────────────────────
    @staticmethod
    def _xy(pt):
        return pt['x'], pt['y']

    def _event(self, t, text):
        self.log.append((round(t, 1), text))

    def _fail(self, t, reason):
        self.failed_phase, self.phase, self.reason = self.phase, 'failed', reason
        self._event(t, 'FAILED: ' + reason)
        return 0.0, 0.0

    def _new_turn(self, leg):
        (gx, gy), (hx, hy) = self._xy(leg['from']), self._xy(leg['to'])
        return HeadlandTurn(self.rows, (gx, gy), math.atan2(hy - gy, hx - gx), **self.turn_kw)

    def _enter_alley(self, t, how):
        self.follower.reset()
        self.rows_both_scans = 0
        self.phase = 'alley'
        self._event(t, f'alley {self.legs[self.leg_i]["alley"]} ({self.leg_i + 1}/{len(self.legs)}): '
                       f'following the rows{how}')

    def _seed_rows(self):
        """Inside an alley with a known pose: tell the row detector where the rows should be."""
        if not (self.est.has_position and self.est.heading_known):
            return
        leg = self.legs[self.leg_i]
        x, y, yaw = self.est.pose()
        along, lateral, length = alley_position(leg, x, y, self.headland_offset)
        if not 0.0 <= along <= length:
            return
        a, b = self._xy(leg['from']), self._xy(leg['to'])
        heading = wrap(yaw - math.atan2(b[1] - a[1], b[0] - a[0]))
        if abs(heading) < math.radians(40):
            self.follower.detector.seed(heading, lateral)

    def retry(self):
        """After 'failed': try the same step again (e.g. once a person has cleared the way)."""
        if self.phase != 'failed':
            return False
        self.phase, self.reason = self.failed_phase, None
        if self.phase in ('alley', 'detour'):
            self.phase = 'alley'
            self.follower.reset()
            self._seed_rows()
        elif self.phase == 'exit':
            self._start_exit(self.exit_leg)
        elif self.phase in ('turn', 'approach'):
            leg = self.legs[self.leg_i + 1] if self.phase == 'turn' else self.legs[self.leg_i]
            self.turn = self._new_turn(leg)
        elif self.phase == 'calibrate':
            self._cal = None
        self._event(self.t, f'retrying ({self.phase})')
        return True

    # ── phases ────────────────────────────────────────────────────────────────
    def _start(self, points, t):
        if not self.est.has_position:
            return 0.0, 0.0                                    # wait for the first GPS fix
        leg = self.legs[0]
        along, lateral, _ = alley_position(leg, *self.est.pose()[:2], self.headland_offset)
        rows = RowDetector().update(points)
        looks_down = (rows.seen == 'both' and min(rows.ahead_left, rows.ahead_right) > 2.0
                      and abs(rows.heading) < math.radians(30))
        if looks_down and -self.headland_offset - 3.0 <= along <= 0.5 and abs(lateral) < 0.8:
            self._event(t, 'start: already in front of alley 1')
            self._enter_alley(t, '')
            return 0.0, 0.0
        self.phase = 'calibrate'
        if not self.est.heading_known:
            self._event(t, 'start: finding the heading (driving straight with GPS)')
        return 0.0, 0.0

    def _calibrate(self, points, t):
        c = CALIBRATE
        if self.est.heading_known:
            leg = self.legs[0]
            x, y, yaw = self.est.pose()
            along, lateral, length = alley_position(leg, x, y, self.headland_offset)
            (ax, ay), (bx, by) = self._xy(leg['from']), self._xy(leg['to'])
            off = wrap(yaw - math.atan2(by - ay, bx - ax))
            if (-self.headland_offset - 3.0 <= along <= length - 1.0 and abs(lateral) < 0.8
                    and abs(off) < math.radians(30)):
                self._event(t, 'heading known: already on the line of alley 1')
                self._enter_alley(t, '')
                return 0.0, 0.0
            self.turn = self._new_turn(leg)
            self.phase = 'approach'
            self._event(t, 'heading known: driving to alley 1 (A*)')
            return 0.0, 0.0
        if self._cal is None:
            self._cal = {'start_dist': self.distance, 'dodge_to': None}
        cal = self._cal
        if self.distance - cal['start_dist'] > c['max_distance']:
            return self._fail(t, 'no heading from GPS after driving straight')
        if cal['dodge_to'] is not None:                        # turning away from something
            err = wrap(cal['dodge_to'] - self.odom[2])
            if abs(err) > math.radians(3):
                return 0.0, math.copysign(0.5, err)
            cal['dodge_to'] = None
        blocked = any(c['front'] < x <= c['front'] + c['bubble'] and abs(y) <= c['half_width']
                      for x, y in points)
        if blocked:
            cal['dodge_to'] = wrap(self.odom[2] + math.radians(c['dodge_angle']))
            return 0.0, 0.0
        return c['speed'], 0.0

    def _alley(self, points, t):
        f, est = self.follower, self.est
        leg = self.legs[self.leg_i]
        v, w = f.step(points, t, self.odom)
        e = f.estimate
        self._remember(points, t)
        along = row_len = None
        if est.has_position:
            along, _, row_len = alley_position(leg, *est.pose()[:2], self.headland_offset)
        # trust the rows for the position only where they're surely this alley's rows: between
        # them, or in front of them looking down them. Not past the row end: a tractor or a shed
        # beyond it can look like "more row"
        trusted = along is None or 0.5 <= along <= row_len - 0.5 or (
            along < 0.5 and e is not None and min(e.ahead_left, e.ahead_right) > 2.0)
        if e is not None and e.seen == 'both' and f.state == 'following' and trusted:
            est.update_rows(self._xy(leg['from']), self._xy(leg['to']), e.offset, e.heading)
        self._row_end_landmark(leg, e, along, row_len)
        if e is not None and e.seen == 'both':
            self.rows_both_scans += 1
        if self._no_rows(f, along, row_len):
            v, w = self._gps_lane(leg, points, t)
        if (f.state == 'blocked' and along is not None and along < 0.3 and est.heading_known
                and f.obstacles.blocked_for(t) > self.reapproach_after):
            self.turn = self._new_turn(leg)
            self.phase = 'approach'
            self._event(t, f'blocked at the entry of alley {leg["alley"]}: approaching it again (A*)')
            return 0.0, 0.0
        if (along is not None and est.heading_known and along >= row_len + 0.8
                and f.state not in ('lost', 'stuck')):
            f.state = 'row_end'
        if (f.state == 'lost' and along is not None and est.heading_known
                and along >= row_len - self.LOST_NEAR_END):
            # no rows in view, but it is at the row end anyway (e.g. it stopped there and the
            # rows are now behind a forward-looking LiDAR): the alley is done, not lost
            f.state = 'row_end'
        out = self._blocked_in_alley(leg, along, row_len, t)
        if out is not None:
            return out
        if f.state in ('lost', 'stuck'):
            what = 'lost the rows' if f.state == 'lost' else 'blocked by an obstacle too long'
            return self._fail(t, f'alley {leg["alley"]}: {what}')
        if f.state != 'row_end':
            return v, w
        self.alleys_done += 1
        self._event(t, f'alley {leg["alley"]} done')
        if self.leg_i + 1 >= len(self.legs):
            self.phase = 'done'
            self._event(t, f'route done: {self.alleys_done} alleys'
                           + (f', skipped (blocked): {self.skipped}' if self.skipped else ''))
            return 0.0, 0.0
        nxt = self.legs[self.leg_i + 1]
        self.turn = self._new_turn(nxt)
        self.phase = 'turn'
        self._event(t, f'turning to alley {nxt["alley"]} (A*)')
        return 0.0, 0.0

    LOST_NEAR_END = 1.0            # m before the row end: losing the rows there means they ended
    ROW_END_EARLY = 3.0            # m: the LiDAR's "rows ended" further before the known end is not believed
    def _no_rows(self, f, along, row_len):
        """Drive by the pose estimate instead of the rows? When nothing row-like is in view, or
        the 'rows' ended well before where this alley ends (a gap, a line of parked cars)."""
        if along is None or not (self.est.has_position and self.est.heading_known) or f.state == 'stuck':
            return False
        if f.state in ('searching', 'lost', 'gps_lane'):
            return True
        if f.state == 'one_side' and self.rows_both_scans < 30:
            return True             # one "row" but never two (parked cars on one side): not an alley
        return f.state == 'row_end' and along < row_len - self.ROW_END_EARLY

    def _gps_lane(self, leg, points, t):
        """No rows in view: pure pursuit along the leg's line (from -> to) with the estimated
        pose, slower, with the same obstacle stop as the row follower. Sets the follower state
        to 'gps_lane' (or 'blocked' / 'stuck', so the blocked-alley question still works)."""
        f, p = self.follower, GPS_LANE
        x, y, yaw = self.est.pose()
        (ax, ay), (bx, by) = self._xy(leg['from']), self._xy(leg['to'])
        n = math.hypot(bx - ax, by - ay)
        ux, uy = (bx - ax) / n, (by - ay) / n
        s = (x - ax) * ux + (y - ay) * uy + p['lookahead']
        tx, ty = ax + s * ux, ay + s * uy
        alpha = wrap(math.atan2(ty - y, tx - x) - yaw)
        factor = f.obstacles.update(points, t, math.tan(max(-1.2, min(1.2, alpha))), 0.0)
        if factor == 0.0:
            f.state = 'stuck' if f.obstacles.blocked_for(t) > f.p['give_up_after'] else 'blocked'
            return 0.0, 0.0
        f.state = 'gps_lane'
        if abs(alpha) > math.radians(p['pivot_angle']):
            return 0.0, math.copysign(p['turn_rate'], alpha)
        v = p['speed'] * factor * max(0.3, math.cos(alpha))
        w = 2.0 * v * math.sin(alpha) / max(0.5, math.hypot(tx - x, ty - y))
        return v, max(-p['max_w'], min(p['max_w'], w))

    END_POST_TO_LAST_POINT = 1.2   # m: the last row point seen may be a guy-wire anchor beyond the end post
    ROWS_DISAGREE = 1.5            # m: one row "longer" than the other by more = something stands there

    def _row_end_landmark(self, leg, e, along, row_len):
        """Near the end of the alley the LiDAR sees how far ahead the rows still go (to their
        last point). That point is the end post or an anchor up to 1.2 m beyond it, so the rover
        is between (row end - ahead) and (row end + 1.2 - ahead) along the alley. Clamping the
        estimate into that range corrects the along-alley drift that odometry and plain GPS
        can't, before every headland turn. The lower bound only holds when the end itself is in
        view (well inside the LiDAR window). If one row seems to go on more than 1.5 m further
        than the other, something (a tractor, a shed) stands beyond its end: then only the
        shorter row is used."""
        if (e is None or e.seen != 'both' or along is None or not self.est.heading_known
                or not row_len - 8.0 <= along <= row_len + 1.0):
            return
        near, far = min(e.ahead_left, e.ahead_right), max(e.ahead_left, e.ahead_right)
        if near <= 0.0:
            return
        ahead = near if far - near > self.ROWS_DISAGREE else far
        hi = self.headland_offset + row_len + self.END_POST_TO_LAST_POINT - ahead
        lo = self.headland_offset + row_len - ahead if ahead < 5.5 else -1e9
        self.est.constrain_along(self._xy(leg['from']), self._xy(leg['to']), lo, hi)

    # ── blocked in an alley: detour / skip / wait ─────────────────────────────
    def _remember(self, points, t):
        if not (self.est.has_position and self.est.heading_known):
            return
        x, y, yaw = self.est.pose()
        c, s = math.cos(yaw), math.sin(yaw)
        self.recent.append((t, [(x + c * px - s * py, y + s * px + c * py)
                                for px, py in points if math.hypot(px, py) <= 6.0]))
        while self.recent and t - self.recent[0][0] > 3.0:
            self.recent.popleft()

    def _plan_detour(self, leg, along, row_len, t):
        """A* from here to the alley centre line just behind the obstacle. Returns the turn
        object (with its path, or path None if there is no way through)."""
        ob = self.follower.obstacles
        dist = ob.distance if ob.distance is not None else ob.p['stop_distance']
        goal_along = min(along + ob.p['front'] + dist + OBSTACLE_DEPTH + 1.2, row_len - 0.5)
        (ax, ay), (bx, by) = self._xy(leg['from']), self._xy(leg['to'])
        n = math.hypot(bx - ax, by - ay)
        ux, uy = (bx - ax) / n, (by - ay) / n
        s = self.headland_offset + goal_along
        goal = (ax + s * ux, ay + s * uy)
        turn = HeadlandTurn(self.rows, goal, math.atan2(uy, ux), scans=list(self.recent),
                            **dict(self.turn_kw, **DETOUR))
        turn.plan_now(self.est.pose(), t)
        return turn

    def _blocked_in_alley(self, leg, along, row_len, t):
        f = self.follower
        if f.state != 'blocked':
            if self.question:                                  # it went away by itself
                self._event(t, 'the way is clear again: driving on')
                self.question = None
            f.p['give_up_after'] = self._give_up
            return None
        if (self.detour_mode == 'off' or along is None or along < 0.3 or not self.est.heading_known
                or f.obstacles.blocked_for(t) < self.ask_after or t < self.no_ask_until):
            return None
        if self.question is None:
            turn = self._plan_detour(leg, along, row_len, t)
            kind = 'detour' if turn.path else 'skip'
            self.question = {'kind': kind, 'alley': leg['alley'], 't': round(t, 1), '_turn': turn,
                             'path': turn.path,
                             'text': (f'Blocked in alley {leg["alley"]}. A* found a way around: go around?'
                                      if turn.path else
                                      f'Blocked in alley {leg["alley"]} and there is no way around. '
                                      'Skip this alley (come back at the end)?'),
                             'options': (['detour', 'skip', 'wait'] if turn.path else ['skip', 'wait'])}
            f.p['give_up_after'] = float('inf')                # the operator decides now
            self._event(t, self.question['text'])
            if self.detour_mode == 'auto':
                return self.answer(kind)
        return 0.0, 0.0

    @property
    def _give_up(self):
        return self.follower_give_up

    def answer(self, choice):
        """The operator's answer to the pending question: 'detour', 'skip' or 'wait'."""
        q = self.question
        if q is None or choice not in q['options']:
            return False
        self.question = None
        self.follower.p['give_up_after'] = self._give_up
        leg = self.legs[self.leg_i]
        if choice == 'detour':
            self.turn = q['_turn']
            self.phase = 'detour'
            self._event(self.t, f'going around the obstacle in alley {leg["alley"]} (A*)')
        elif choice == 'skip':
            self.skips[leg['alley']] = self.skips.get(leg['alley'], 0) + 1
            self._start_exit(leg)
            self._event(self.t, f'skipping alley {leg["alley"]}: turning round and following the rows back out')
        else:
            self.no_ask_until = self.t + 30.0
            self._event(self.t, 'waiting for the obstacle to go away')
        return 0.0, 0.0

    def _detour(self, points, t):
        v, w = self.turn.step(points, t, self.est.pose())
        if self.turn.state == 'done':
            self._enter_alley(t, ', back on the centre line behind the obstacle')
            return 0.0, 0.0
        if self.turn.state == 'failed':
            self._enter_alley(t, ': the detour did not work out')
            return 0.0, 0.0
        return v, w

    def _start_exit(self, leg):
        self.exit_leg = leg
        self.exit_back = reverse_leg(leg)               # the same alley, driven back out
        self.exit_turned = False
        self.phase = 'exit'

    def _exit(self, points, t):
        """Turn round on the spot, then follow the rows back out (row follower, obstacle stop)."""
        back = self.exit_back
        (ax, ay), (bx, by) = self._xy(back['from']), self._xy(back['to'])
        back_yaw = math.atan2(by - ay, bx - ax)
        if not self.exit_turned:
            err = wrap(back_yaw - self.est.pose()[2])
            if abs(err) > math.radians(10):
                return 0.0, math.copysign(min(0.5, max(0.15, abs(err))), err)
            self.exit_turned = True
            self.follower.reset()
        f = self.follower
        v, w = f.step(points, t, self.odom)
        e = f.estimate
        along, _, row_len = alley_position(back, *self.est.pose()[:2], self.headland_offset)
        if e is not None and e.seen == 'both' and f.state == 'following' and 0.5 <= along <= row_len - 0.5:
            self.est.update_rows((ax, ay), (bx, by), e.offset, e.heading)
        if self._no_rows(f, along, row_len):
            v, w = self._gps_lane(back, points, t)
        if along >= row_len + 0.8 and f.state != 'stuck':
            f.state = 'row_end'
        if f.state in ('lost', 'stuck'):
            return self._fail(t, f'could not get back out of alley {self.exit_leg["alley"]} ({f.state})')
        if f.state != 'row_end':
            return v, w
        # out: drive the rest from here, the skipped alley again at the end (once)
        leg = self.exit_leg
        x, y, _ = self.est.pose()
        rest = reorder_legs(self.legs[self.leg_i + 1:], x, y)
        if self.skips[leg['alley']] < 2:
            # try it again from whichever end is nearer then (no drive round the whole vineyard)
            ex, ey = (rest[-1]['to']['x'], rest[-1]['to']['y']) if rest else (x, y)
            rest.append(min((leg, reverse_leg(leg)), key=lambda c: math.hypot(c['from']['x'] - ex,
                                                                               c['from']['y'] - ey)))
        else:
            self.skipped.append(leg['alley'])
            self._event(t, f'alley {leg["alley"]} still blocked: leaving it out')
        self.legs = self.legs[:self.leg_i] + rest
        if self.leg_i >= len(self.legs):
            self.phase = 'done'
            self._event(t, f'route done: {self.alleys_done} alleys, skipped (blocked): {self.skipped}')
            return 0.0, 0.0
        self.turn = self._new_turn(self.legs[self.leg_i])
        self.phase = 'approach'
        self._event(t, f'out of alley {leg["alley"]}: on to alley {self.legs[self.leg_i]["alley"]} (A*)')
        return 0.0, 0.0

    def _turn(self, points, t):
        if not self.est.has_position or not self.est.heading_known:
            return self._fail(t, 'no position for driving in the headland')
        v, w = self.turn.step(points, t, self.est.pose())
        if self.turn.state == 'failed':
            return self._fail(t, 'no way through the headland')
        if self.turn.state == 'done':
            if self.phase == 'turn':
                self.leg_i += 1
            self._enter_alley(t, f', lined up by {self.turn.align_source}')
            return 0.0, 0.0
        return v, w

    # ── reporting ─────────────────────────────────────────────────────────────
    def status(self):
        leg = self.legs[min(self.leg_i, len(self.legs) - 1)]
        d = {'phase': self.phase, 'alley': leg['alley'], 'alley_index': self.leg_i + 1,
             'alleys': len(self.legs), 'alleys_done': self.alleys_done,
             'distance': round(self.distance, 1)}
        if self.phase == 'alley':
            d['follower'] = self.follower.status()
        elif self.phase in ('turn', 'approach', 'detour', 'exit'):
            d['turn'] = self.turn.state
            if self.turn.path:
                d['path'] = [[round(a, 2), round(b, 2)] for a, b in self.turn.path]
        if self.question:
            d['question'] = {k: v for k, v in self.question.items() if not k.startswith('_')}
        if self.skipped:
            d['skipped'] = self.skipped
        if self.reason:
            d['reason'] = self.reason
        p = self.est.pose()
        if p and self.est.has_position:
            d['pose'] = [round(p[0], 2), round(p[1], 2), round(math.degrees(p[2]), 1)]
            d['heading_known'] = self.est.heading_known
        return d
