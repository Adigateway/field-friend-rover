"""
Step 5a: where is the rover in the vineyard? (x, y, yaw in the vineyard's local metres)

Three sources, each good at something different:

  odometry  smooth and fine over short distances, but drifts (the tracks slip, especially
            when turning on the spot: the real heading error can be ~10 % of the turn)
  GPS       no drift, but noisy, and under the canopy (RTK float) off by tens of cm
  the rows  inside an alley the row detector knows the sideways position and the heading
            relative to the rows to about a centimetre / degree, and the route knows where
            that alley is. That is the best heading source there is.

How they're combined: the pose is the odometry pose moved by a correction (dx, dy, dyaw).
Odometry moves the rover smoothly, and every GPS fix or row measurement nudges the correction
a little towards what it says. Nothing here ever jumps.

Until a heading is known (from the rows, or from driving straight with GPS), `heading_known`
is False and the pose should not be used to steer.
"""
import math

from vineyard_nav.geo import to_local, wrap


class PoseEstimator:
    def __init__(self, lat0, lon0, gps_gain=0.15, row_gain=0.3, gps_heading_dist=2.0, plain_gps_gain=0.05,
                 plain_heading_dist=6.0, plain_gps_bound=2.0, rtk_gate=1.5, bound_after_fixes=150):
        self.lat0, self.lon0 = lat0, lon0
        self.gps_gain = gps_gain              # share of the GPS error corrected per RTK fix
        self.plain_gps_gain = plain_gps_gain  # ... per imprecise fix, beyond plain_gps_bound only
        self.plain_gps_bound = plain_gps_bound  # m: imprecise GPS only stops gross drift
        self.row_gain = row_gain              # share of the row error corrected per scan
        self.rtk_gate = rtk_gate              # m: an RTK fix further off than this is ignored
        self.gps_disagree = None              # m, while RTK fixes are being ignored
        # imprecise GPS only bounds the estimate once the rows haven't corrected it for this
        # many fixes (150 = 30 s at 5 Hz): right after the rows, the estimate is far better than
        # the 2 m bound, so a fix that far off is the GPS's fault (multipath, a jump)
        self.bound_after_fixes = bound_after_fixes
        self.fixes_since_rows = None          # None = the rows never corrected it
        self.gps_heading_dist = gps_heading_dist      # m of straight driving for a heading (RTK)
        self.plain_heading_dist = plain_heading_dist  # ... without RTK (noisier, so longer)
        self.dx = self.dy = self.dyaw = 0.0   # correction: vineyard = rotate(dyaw) * odom + (dx, dy)
        self.odom = None                      # last odometry pose (x, y, yaw)
        self.has_position = False
        self.heading_known = False
        self._straight = None                 # (gps x, y, odom x, y, yaw) at the start of a straight
        self._rejected = []                   # offsets (gps - estimate) of RTK fixes rejected in a row
        self._regaining = False               # those agreed: following RTK back in

    # ── the current estimate ──────────────────────────────────────────────────
    def pose(self):
        if self.odom is None:
            return None
        ox, oy, oyaw = self.odom
        c, s = math.cos(self.dyaw), math.sin(self.dyaw)
        return self.dx + c * ox - s * oy, self.dy + s * ox + c * oy, wrap(oyaw + self.dyaw)

    def _shift(self, ex, ey, gain):
        self.dx += gain * ex
        self.dy += gain * ey

    def _rotate_to(self, yaw):
        """Change the heading correction so the pose has `yaw`, keeping its position."""
        x, y, old = self.pose()
        self.dyaw = wrap(self.dyaw + wrap(yaw - old))
        nx, ny, _ = self.pose()
        self.dx += x - nx
        self.dy += y - ny

    # ── inputs ────────────────────────────────────────────────────────────────
    def update_odom(self, x, y, yaw):
        self.odom = (x, y, yaw)

    def update_gps(self, lat, lon, rtk=True):
        """rtk: the fix is centimetre-accurate (RTK FIXED). RTK float (tens of cm, common for a
        few seconds after leaving the canopy) and plain GPS (about a metre, wandering slowly)
        count as imprecise. They only keep the estimate within `plain_gps_bound` m of the GPS
        (to catch gross drift): their error wanders too slowly to average out, and while the
        rover stands still for a while, even gentle nudges would add up to the full GPS error.
        Accuracy comes from the rows and the row ends instead."""
        if self.odom is None:
            return
        gx, gy = to_local(lat, lon, self.lat0, self.lon0)
        x, y, yaw = self.pose()
        if self.fixes_since_rows is not None:
            self.fixes_since_rows += 1
        if not self.has_position:
            self._shift(gx - x, gy - y, 1.0)
            self.has_position = True
        elif rtk:
            # Plausibility check: once the heading is known, odometry + rows don't jump. An RTK
            # fix far from them is wrong (multipath, a wrong base station), not the rover.
            d = math.hypot(gx - x, gy - y)
            if self.heading_known and d > self.rtk_gate and not self._regaining:
                self.gps_disagree = d
                if not self._rtk_agrees(gx - x, gy - y):
                    return
                self._regaining = True                    # the estimate drifted, not the GPS
            elif d <= self.rtk_gate:
                self._regaining = False
                self._rejected = []
            self.gps_disagree = None
            self._shift(gx - x, gy - y, self.gps_gain)
        else:
            self._rejected = []
            d = math.hypot(gx - x, gy - y)
            rows_recent = self.fixes_since_rows is not None and self.fixes_since_rows < self.bound_after_fixes
            self.gps_disagree = d if rows_recent and d > self.plain_gps_bound else None
            if self.gps_disagree is None and d > self.plain_gps_bound:                # only the part beyond the bound
                f = (d - self.plain_gps_bound) / d
                self._shift(f * (gx - x), f * (gy - y), self.plain_gps_gain)
        self._gps_heading(gx, gy, self.gps_heading_dist if rtk else self.plain_heading_dist, rtk)

    REGAIN_FIXES = 10       # RTK fixes in a row (2 s) that must agree before a far-off RTK is believed
    REGAIN_SPREAD = 0.3     # m: ... all within this of their mean offset

    def _rtk_agrees(self, ox, oy):
        """An RTK fix far from the estimate is normally a GPS error (multipath, a wrong base
        station) and ignored. But after a long outage without rows the estimate itself can have
        drifted that far: then the RTK fixes keep agreeing with each other. 10 in a row within
        0.3 m of the same offset, and no rows correcting the position recently, means the GPS is
        right: True, and it follows the GPS back in (smoothly, gps_gain per fix)."""
        r = self._rejected
        r.append((ox, oy))
        del r[:-self.REGAIN_FIXES]
        if len(r) < self.REGAIN_FIXES:
            return False
        if self.fixes_since_rows is not None and self.fixes_since_rows < self.ROWS_FRESH:
            return False                                  # the rows know better
        mx, my = sum(o[0] for o in r) / len(r), sum(o[1] for o in r) / len(r)
        return all(math.hypot(o[0] - mx, o[1] - my) <= self.REGAIN_SPREAD for o in r)

    ROWS_FRESH = 25         # fixes (5 s): the rows corrected the heading this recently
    GPS_HEADING_GAIN = 0.5  # share of the RTK track heading error corrected per straight stretch
    REFINE_DIST = 1.0       # m of straight RTK track for such a correction

    def _gps_heading(self, gx, gy, needed, rtk=True):
        """Driving straight: the direction of the GPS track is the heading. Before the heading is
        known it is taken as it is. After that, the rows give a better one; but with no rows
        for a while (a long headland, or no vineyard at all) the odometry heading drifts with
        every turn on the spot, so straight stretches of RTK track keep nudging it."""
        if self.heading_known and not (rtk and (self.fixes_since_rows is None
                                                or self.fixes_since_rows >= self.ROWS_FRESH)):
            self._straight = None
            return
        ox, oy, oyaw = self.odom
        st = self._straight
        if st is None or abs(wrap(oyaw - st[4])) > math.radians(3):
            self._straight = (gx, gy, ox, oy, oyaw)        # (re)start a straight stretch
            return
        if self.heading_known:
            needed = min(needed, self.REFINE_DIST)
        odo_dist = math.hypot(ox - st[2], oy - st[3])
        if odo_dist >= needed:
            gps_dist = math.hypot(gx - st[0], gy - st[1])
            if abs(gps_dist - odo_dist) > max(0.5, 0.3 * odo_dist):
                # the GPS did not move like the wheels (a jump, multipath): not a usable track
                self._straight = (gx, gy, ox, oy, oyaw)
                return
            track = math.atan2(gy - st[1], gx - st[0])
            moved = math.atan2(oy - st[3], ox - st[2])
            backwards = abs(wrap(moved - oyaw)) > math.pi / 2
            target = wrap(wrap(track + (math.pi if backwards else 0.0)) + wrap(oyaw - moved))
            if self.heading_known:
                yaw = self.pose()[2]
                self._rotate_to(wrap(yaw + self.GPS_HEADING_GAIN * wrap(target - yaw)))
                self._straight = (gx, gy, ox, oy, oyaw)       # next stretch starts here
            else:
                self._rotate_to(target)
                self.heading_known = True

    def constrain_along(self, alley_from, alley_to, lo, hi):
        """The rows' end, seen by the LiDAR, says the rover is between `lo` and `hi` m along the
        alley (measured from alley_from). Move the estimate along the alley into that range.
        This is the only precise along-the-alley measurement without RTK: odometry drifts ~1 %
        and plain GPS is about a metre off."""
        if self.odom is None or not self.has_position or hi < lo:
            return
        ax, ay = alley_from
        ux, uy = alley_to[0] - ax, alley_to[1] - ay
        n = math.hypot(ux, uy)
        ux, uy = ux / n, uy / n
        x, y, _ = self.pose()
        along = (x - ax) * ux + (y - ay) * uy
        target = min(max(along, lo), hi)
        if target != along:
            self._shift((target - along) * ux, (target - along) * uy, 1.0)

    def update_rows(self, alley_from, alley_to, offset, heading):
        """In an alley: the row detector says the rover is `offset` m left of the alley centre
        and points `heading` rad left of the rows. alley_from/to: (x, y) of the alley's centre
        line in the driving direction (from the route)."""
        if self.odom is None:
            return
        self.fixes_since_rows = 0
        ax, ay = alley_from
        ux, uy = alley_to[0] - ax, alley_to[1] - ay
        n = math.hypot(ux, uy)
        ux, uy = ux / n, uy / n
        alley_yaw = math.atan2(uy, ux)
        # heading: straight from the rows
        target_yaw = wrap(alley_yaw + heading)
        if not self.heading_known:
            self._rotate_to(target_yaw)
            self.heading_known = True
        else:
            x, y, yaw = self.pose()
            self._rotate_to(wrap(yaw + self.row_gain * wrap(target_yaw - yaw)))
        # sideways position: on the line `offset` left of the centre line
        x, y, _ = self.pose()
        lateral = -(x - ax) * uy + (y - ay) * ux           # current estimate, + = left
        e = offset - lateral
        self._shift(-uy * e, ux * e, self.row_gain if self.has_position else 1.0)
        if not self.has_position:
            # along the alley nothing is known yet: put it at the alley start
            x, y, _ = self.pose()
            along = (x - ax) * ux + (y - ay) * uy
            self._shift(-along * ux, -along * uy, 1.0)
            self.has_position = True
