"""
Step 4: is something blocking the alley in front of the rover?

The row lines from the RowDetector tell exactly where the alley is, so the rover's path is a
known strip: as wide as the rover plus a margin, following the alley centre line ahead.
Any LiDAR point inside that strip is something in the way (a bucket, a fallen branch, a
person). Points outside it (the vines, leaves hanging off the rows) don't matter.

    row  ·  ·  ·  ·  ·  ·  ·  ·  ·  ·  ·
            ┌───────────┬─────────────────┐
     rover ▶│ stop zone │    slow zone    │      <- the strip, ahead of the rover's front
            └───────────┴─────────────────┘
    row  ·  ·  ·  ·  ·  ·  ·  ·  ·  ·  ·

  slow zone: the rover slows down the closer the obstacle is
  stop zone: the rover stops and waits; it drives on once the strip has been clear for
             `clear_time` s (a person walked away, an obstacle was removed)

Only the CURRENT scan is used (not the point memory), so a person who walks off is not
remembered as still standing there. A point must be seen in `confirm_scans` scans in a row
before the rover reacts, so one noisy reading doesn't stop it.

Limitation: a 2D LiDAR only sees at its own height. Something lower (a low branch on the
ground) or higher (a hanging cane) is invisible to it. The RealSense could cover that later.
"""
DEFAULTS = {
    'half_width': 0.4,       # m: half the rover width (0.3) + 0.1 margin
    'front': 0.5,            # m from the rover centre to its front
    'stop_distance': 0.6,    # m ahead of the front: stop
    'slow_distance': 2.5,    # m ahead of the front: start slowing down
    'min_slow_factor': 0.3,  # slowest speed in the slow zone, as a share of normal speed
    'min_points': 2,         # points in the strip to count as an obstacle
    'confirm_scans': 2,      # consecutive scans before reacting
    'clear_time': 2.0,       # s the stop zone must be empty before driving on
}


class ObstacleCheck:
    def __init__(self, **params):
        unknown = set(params) - set(DEFAULTS)
        if unknown:
            raise TypeError(f'unknown obstacle parameters: {sorted(unknown)}')
        self.p = dict(DEFAULTS)
        self.p.update(params)
        self.reset()

    def reset(self):
        self.seen_scans = 0          # consecutive scans with something in the strip
        self.blocked_since = None    # time the rover stopped, or None
        self.last_blocked = None     # last time the stop zone was occupied
        self.distance = None         # m from the rover's front to the nearest obstacle point
        self.points = []             # obstacle points (rover frame), for drawing

    def strip_points(self, points, m=0.0, centre=0.0):
        """Points in the rover's path, ahead of its front up to the slow distance. The path
        covers both the alley centre line (where it's heading) and straight ahead (where it is
        now, if it's off-centre), each widened by half_width."""
        p = self.p
        x0, x1, hw = p['front'], p['front'] + p['slow_distance'], p['half_width']
        out = []
        for x, y in points:
            if x0 < x <= x1:
                c = m * x + centre
                if min(c, 0.0) - hw <= y <= max(c, 0.0) + hw:
                    out.append((x, y))
        return out

    def update(self, points, t, m=0.0, centre=0.0):
        """Returns a speed factor: 1 = clear, 0..1 = slow down, 0 = stopped."""
        p = self.p
        hits = self.strip_points(points, m, centre)
        if len(hits) >= p['min_points']:
            self.seen_scans += 1
        else:
            self.seen_scans = 0
        confirmed = self.seen_scans >= p['confirm_scans']
        self.points = hits if confirmed else []
        self.distance = min(x for x, _ in hits) - p['front'] if confirmed else None

        if confirmed and self.distance <= p['stop_distance']:
            self.last_blocked = t
            if self.blocked_since is None:
                self.blocked_since = t
            return 0.0
        if self.blocked_since is not None:
            # stopped: wait until the stop zone has been clear long enough
            if t - self.last_blocked < p['clear_time']:
                return 0.0
            self.blocked_since = None
        if confirmed:
            span = p['slow_distance'] - p['stop_distance']
            share = (self.distance - p['stop_distance']) / span
            return p['min_slow_factor'] + (1.0 - p['min_slow_factor']) * max(0.0, min(1.0, share))
        return 1.0

    @property
    def blocked(self):
        return self.blocked_since is not None

    def blocked_for(self, t):
        return 0.0 if self.blocked_since is None else t - self.blocked_since
