"""
Driving the route: alley -> headland turn -> alley -> ... (no ROS in here).

Feed it every sensor reading; it returns the (v, w) command for each scan:

    m = Mission(vineyard_spec, route)
    m.on_odom(x, y, yaw)                 # raw /odom
    m.on_gps(lat, lon, rtk)              # /fix
    v, w = m.on_scan(points, t)          # /scan as points in the rover frame

Phases (Mission.phase):
  alley    row following (row_follow.py) with the obstacle stop (obstacle.py)
  turn     headland turn to the next alley (headland.py, A*)
  done     every alley of the route driven
  failed   lost the rows, blocked too long, or no way through the headland

While in an alley the rows correct the position estimate (only while really between the
rows), and the row end is taken either from the LiDAR or from the position (0.8 m past the
row ends), whichever comes first.
"""
import math

from vineyard_nav.headland import HeadlandTurn
from vineyard_nav.localization import PoseEstimator
from vineyard_nav.route import alley_position
from vineyard_nav.row_detect import RowDetector
from vineyard_nav.row_follow import RowFollower
from vineyard_nav.vineyard_file import rows_local


class Mission:
    def __init__(self, spec, route, follower_kw=None, turn_kw=None, alleys=None):
        """alleys: drive only the first N alleys of the route (None = all)."""
        self.route = route
        self.legs = [leg for leg in route['legs'] if leg['type'] == 'alley']
        if alleys is not None:
            self.legs = self.legs[:alleys]
        self.headland_offset = route['settings']['headland_offset']
        self.rows = [r[1:] for r in rows_local(spec)]
        self.est = PoseEstimator(spec['origin']['lat'], spec['origin']['lon'])
        self.follower = RowFollower(RowDetector(), **(follower_kw or {}))
        self.turn_kw = turn_kw or {}
        self.turn = None
        self.leg_i = 0
        self.phase = 'alley'
        self.reason = None
        self.log = []                 # (t, event)
        self.t = 0.0

    # ── sensors ───────────────────────────────────────────────────────────────
    def on_odom(self, x, y, yaw):
        self.odom = (x, y, yaw)
        self.est.update_odom(x, y, yaw)

    def on_gps(self, lat, lon, rtk=True):
        self.est.update_gps(lat, lon, rtk)

    def on_scan(self, points, t):
        self.t = t
        if self.phase == 'alley':
            return self._alley(points, t)
        if self.phase == 'turn':
            return self._turn(points, t)
        return 0.0, 0.0

    # ── phases ────────────────────────────────────────────────────────────────
    @staticmethod
    def _xy(pt):
        return pt['x'], pt['y']

    def _event(self, t, text):
        self.log.append((round(t, 1), text))

    def _alley(self, points, t):
        f, est = self.follower, self.est
        leg = self.legs[self.leg_i]
        v, w = f.step(points, t, getattr(self, 'odom', None))
        e = f.estimate
        along = row_len = None
        if est.has_position:
            along, _, row_len = alley_position(leg, *est.pose()[:2], self.headland_offset)
        # trust the rows only while really between them: a tractor or a shed beyond the row
        # end can look like "more row"
        inside = along is None or 0.5 <= along <= row_len - 0.5
        if e is not None and e.seen == 'both' and f.state == 'following' and inside:
            est.update_rows(self._xy(leg['from']), self._xy(leg['to']), e.offset, e.heading)
        if (along is not None and est.heading_known and along >= row_len + 0.8
                and f.state not in ('lost', 'stuck')):
            f.state = 'row_end'
        if f.state in ('lost', 'stuck'):
            self.phase, self.reason = 'failed', f'alley {leg["alley"]}: {f.state}'
            self._event(t, self.reason)
            return 0.0, 0.0
        if f.state != 'row_end':
            return v, w
        self._event(t, f'alley {leg["alley"]} done')
        if self.leg_i + 1 >= len(self.legs):
            self.phase = 'done'
            self._event(t, 'route done')
            return 0.0, 0.0
        nxt = self.legs[self.leg_i + 1]
        (gx, gy), (hx, hy) = self._xy(nxt['from']), self._xy(nxt['to'])
        self.turn = HeadlandTurn(self.rows, (gx, gy), math.atan2(hy - gy, hx - gx), **self.turn_kw)
        self.phase = 'turn'
        self._event(t, f'turning to alley {nxt["alley"]}')
        return 0.0, 0.0

    def _turn(self, points, t):
        if not self.est.has_position or not self.est.heading_known:
            self.phase, self.reason = 'failed', 'no position for the turn'
            return 0.0, 0.0
        v, w = self.turn.step(points, t, self.est.pose())
        if self.turn.state == 'failed':
            self.phase, self.reason = 'failed', 'no way through the headland'
            self._event(t, self.reason)
            return 0.0, 0.0
        if self.turn.state == 'done':
            self.leg_i += 1
            self.follower.reset()
            self.phase = 'alley'
            self._event(t, f'in alley {self.legs[self.leg_i]["alley"]} (aligned by {self.turn.align_source})')
            return 0.0, 0.0
        return v, w

    def status(self):
        d = {'phase': self.phase, 'alley': self.legs[min(self.leg_i, len(self.legs) - 1)]['alley'],
             'alley_index': self.leg_i + 1, 'alleys': len(self.legs)}
        if self.phase == 'alley':
            d['follower'] = self.follower.status()
        elif self.phase == 'turn':
            d['turn'] = self.turn.state
        if self.reason:
            d['reason'] = self.reason
        p = self.est.pose()
        if p and self.est.has_position:
            d['pose'] = [round(p[0], 2), round(p[1], 2), round(math.degrees(p[2]), 1)]
        return d
