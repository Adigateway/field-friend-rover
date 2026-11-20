"""
Step 3a: find the two vine rows beside the rover in a 2D LiDAR scan.

In the rover's frame (x forward, y left) the two rows of an alley are two parallel lines:

    left row:   y = m·x + c_left        (c_left  ≈ +alley_width/2)
    right row:  y = m·x + c_right       (c_right ≈ -alley_width/2)

The shared slope m is the rover's heading error (the rows point at atan(m) from straight
ahead), and the middle line y = m·x + (c_left + c_right)/2 is the alley centre. Driving along
that centre is the whole job of row following.

How the fit works:
  1. Scan -> points in the rover frame. Keep a box around the alley (ahead and a bit behind)
     and drop the rover's own body.
  2. Give each point to the left or right line it is closest to, using last scan's lines as
     the guess. Points further than `gate` from both lines (leaves deep in the alley, an
     obstacle, the next alley's rows) are ignored.
  3. Least-squares fit of both lines at once with one shared slope (rows are parallel).
  4. Repeat 2-3 a few times with a tighter gate.
If only one row is visible (gap, end of a row) the other is assumed alley_width away.

adapt_width (indoor tests: chairs, walls, boxes at no fixed distance): the first guess finds the
nearest line on each side at any distance, and alley_width follows the measured width. With
only one side left (the other one ended or is out of view), the rover keeps following at the
same distance from the side it still sees.
"""
import math

DEFAULTS = {
    'alley_width': 2.2,      # m between row lines (from the route planner when known)
    'x_min': -1.0,           # m, region of interest in the rover frame
    'x_max': 6.0,
    'x_max_acquire': 10.0,   # m, look further ahead while searching for the rows the first time
    'body_x': 0.6,           # m, half length / half width of the rover body, ignored
    'body_y': 0.4,
    'gate': 0.45,            # m, max distance of a point from its line
    'min_points': 6,         # per side, to count the side as seen
    'iterations': 3,
    'smoothing': 0.5,        # 0 = no smoothing, 0.9 = very smooth (slow)
    'end_x': 0.3,            # m: when neither row has points ahead of this, the row has ended
    'adapt_width': False,    # measure the width instead of trusting alley_width (indoors)
    'min_width': 1.0,        # m: with adapt_width, narrower/wider pairs are not a corridor
    'max_width': 4.0,
    'width_smoothing': 0.9,  # how slowly the measured width is followed
    'end_gap': None,         # m: a row only continues ahead up to its first gap longer than
                             # this (indoors: a wall across the end is not more row). None = off
    'min_row_length': None,  # m: a side counts only if its points stretch this far along the
                             # rover (a wall ACROSS the path is short that way). None = off
}


def scan_to_points(ranges, angle_min, increment, mount_x=0.0, range_max=None, mount_y=0.0,
                   mount_yaw=0.0):
    """LaserScan ranges -> [(x, y)] in the rover frame. The laser sits mount_x ahead of the
    centre and mount_y to its left (negative = right), turned mount_yaw (rad, + = left)."""
    pts = []
    c, s = math.cos(mount_yaw), math.sin(mount_yaw)
    for i, r in enumerate(ranges):
        if r is None or not math.isfinite(r) or (range_max and r >= range_max):
            continue
        a = angle_min + i * increment
        lx, ly = r * math.cos(a), r * math.sin(a)
        pts.append((mount_x + c * lx - s * ly, mount_y + s * lx + c * ly))
    return pts


def _fit(left, right):
    """Shared-slope least squares. Returns (m, c_left, c_right); a side without points -> None."""
    num = den = 0.0
    means = []
    for side in (left, right):
        if len(side) < 2:
            means.append(None)
            continue
        mx = sum(p[0] for p in side) / len(side)
        my = sum(p[1] for p in side) / len(side)
        means.append((mx, my))
        for x, y in side:
            num += (x - mx) * (y - my)
            den += (x - mx) ** 2
    m = num / den if den > 1e-6 else 0.0
    cs = [None if mm is None else mm[1] - m * mm[0] for mm in means]
    return m, cs[0], cs[1]


class RowEstimate:
    """Result of one scan. offset > 0: the rover is LEFT of the alley centre.
    heading > 0: the rover points LEFT of the rows (rad)."""

    def __init__(self, m, c_left, c_right, n_left, n_right, rms, ahead_left, ahead_right, seen):
        self.m, self.c_left, self.c_right = m, c_left, c_right
        self.n_left, self.n_right = n_left, n_right
        self.rms = rms
        self.ahead_left, self.ahead_right = ahead_left, ahead_right   # furthest row point ahead (m)
        self.seen = seen                     # 'both', 'left', 'right' or 'none'

    @property
    def centre(self):
        return (self.c_left + self.c_right) / 2

    @property
    def offset(self):
        return -self.centre

    @property
    def heading(self):
        return -math.atan(self.m)

    @property
    def width(self):
        return self.c_left - self.c_right

    def as_dict(self):
        return {'seen': self.seen, 'offset': round(self.offset, 3), 'heading_deg': round(math.degrees(self.heading), 1),
                'width': round(self.width, 2), 'n_left': self.n_left, 'n_right': self.n_right,
                'rms': round(self.rms, 3), 'ahead_left': round(self.ahead_left, 2),
                'ahead_right': round(self.ahead_right, 2)}


class RowDetector:
    def __init__(self, **params):
        unknown = set(params) - set(DEFAULTS)
        if unknown:
            raise TypeError(f'unknown row detector parameters: {sorted(unknown)}')
        self.p = dict(DEFAULTS)
        self.p.update(params)
        self.reset()

    def reset(self):
        w = self.p['alley_width']
        self.m, self.c_left, self.c_right = 0.0, w / 2, -w / 2   # guess: centred and straight
        self.fresh = True

    def seed(self, heading, offset):
        """Start from a known geometry instead of searching (e.g. a retry in the middle of an
        alley, where the pose estimate already knows it): the rover points `heading` rad left of
        the rows and is `offset` m left of the alley centre. Much safer than guessing from one
        sparse scan of a narrow-view LiDAR, which can fit a wrong angle and lock onto it."""
        w = self.p['alley_width']
        self.m = math.tan(-heading)
        centre = -offset / math.cos(heading)
        self.c_left, self.c_right = centre + w / 2, centre - w / 2
        self.fresh = False

    def update(self, points):
        p = self.p
        w = p['alley_width']
        x_max = p['x_max_acquire'] if self.fresh else p['x_max']
        box = [(x, y) for x, y in points
               if p['x_min'] <= x <= x_max and abs(y) <= 1.5 * w
               and not (abs(x) <= p['body_x'] and abs(y) <= p['body_y'])]
        if self.fresh:
            if len(box) < p['min_points']:
                return RowEstimate(self.m, self.c_left, self.c_right, 0, 0, 0.0, -99.0, -99.0, 'none')
            (self._initial_guess_any_width if p['adapt_width'] else self._initial_guess)(box)
        m, cl, cr = self.m, self.c_left, self.c_right
        left = right = []
        for it in range(p['iterations']):
            # wider gate on the very first scan, when the guess may be off
            gate = p['gate'] * (2.0 if self.fresh and it == 0 else 1.0)
            left, right = [], []
            for x, y in box:
                dl, dr = abs(y - (m * x + cl)), abs(y - (m * x + cr))
                if dl < dr and dl < gate:
                    left.append((x, y))
                elif dr <= dl and dr < gate:
                    right.append((x, y))
            ok_l, ok_r = self._is_row(left), self._is_row(right)
            if not ok_l and not ok_r:
                break
            fm, fl, fr = _fit(left if ok_l else [], right if ok_r else [])
            if abs(fm) > 1.0:                # > 45°: nonsense, keep the old lines
                break
            # the rover is always between its two rows: a fit with both rows on one side is the
            # neighbouring alley (happens with a narrow-view LiDAR that, at an angle, sees that
            # alley better than its own)
            if (ok_l and fl < 0.3) or (ok_r and fr > -0.3):
                break
            m = fm
            cl = fl if ok_l else fr + w
            cr = fr if ok_r else fl - w

        ok_l, ok_r = self._is_row(left), self._is_row(right)
        seen = 'both' if ok_l and ok_r else 'left' if ok_l else 'right' if ok_r else 'none'
        if seen == 'both' and abs((cl - cr) - w) > 0.6:
            # implausible width (e.g. an obstacle taken for a row): trust the better side only
            seen = 'left' if len(left) >= len(right) else 'right'
            if seen == 'left':
                cr = cl - w
            else:
                cl = cr + w
        if seen == 'both' and p['adapt_width'] and p['min_width'] <= cl - cr <= p['max_width']:
            k = p['width_smoothing']
            p['alley_width'] = k * w + (1 - k) * (cl - cr)
        if seen != 'none':
            a = 0.0 if self.fresh else p['smoothing']
            self.m = a * self.m + (1 - a) * m
            self.c_left = a * self.c_left + (1 - a) * cl
            self.c_right = a * self.c_right + (1 - a) * cr
            self.fresh = False

        res = ([(y - self.m * x - self.c_left) ** 2 for x, y in left] if ok_l else []) + \
              ([(y - self.m * x - self.c_right) ** 2 for x, y in right] if ok_r else [])
        rms = math.sqrt(sum(res) / len(res)) if res else 0.0   # how scattered the row points are
        return RowEstimate(self.m, self.c_left, self.c_right, len(left) if ok_l else 0,
                           len(right) if ok_r else 0, rms,
                           self._ahead(left) if ok_l else -99.0,
                           self._ahead(right) if ok_r else -99.0, seen)

    def _is_row(self, side):
        """Enough points, and (with min_row_length) stretched along the rover's direction."""
        p = self.p
        if len(side) < p['min_points']:
            return False
        if p['min_row_length'] is None:
            return True
        xs = sorted(x for x, _ in side)
        gap = p['end_gap'] or float('inf')
        start = end = xs[0]
        best = 0.0
        for x in xs[1:]:
            if x - end > gap:
                start = x
            end = x
            best = max(best, end - start)
        return best >= p['min_row_length']

    def _ahead(self, side):
        """How far ahead the row on this side reaches: its furthest point, or with end_gap, the
        end of the first stretch without a gap longer than end_gap."""
        gap = self.p['end_gap']
        xs = sorted(x for x, _ in side)
        if not xs:
            return -99.0
        if gap is None:
            return xs[-1]
        end = xs[0]
        for x in xs[1:]:
            if x - end > gap:
                break
            end = x
        return end

    def _initial_guess_any_width(self, box):
        """Width unknown: for each heading, the nearest line on the left and on the right
        (the closest 10 cm band with enough points), scored by how many points lie on them."""
        p = self.p
        gate, w0, near = p['gate'] / 2, p['alley_width'], p['body_y'] - 0.1
        best = None
        for deg in range(-30, 31, 2):
            m = math.tan(math.radians(deg))
            ys = [y - m * x for x, y in box]
            sides = []
            for sign in (1, -1):
                bins = {}
                for v in ys:
                    d = sign * v
                    if near <= d <= p['max_width']:
                        bins[int(d / 0.1)] = bins.get(int(d / 0.1), 0) + 1
                c = None
                for k in sorted(bins):
                    if bins[k] + bins.get(k + 1, 0) >= p['min_points']:
                        band = [sign * v for v in ys if k * 0.1 <= sign * v < (k + 2) * 0.1]
                        c = sign * sum(band) / len(band)
                        break
                sides.append(c)
            cl, cr = sides
            if cl is not None and cr is not None and not p['min_width'] <= cl - cr <= p['max_width']:
                # too narrow/wide for a corridor: keep the side with more points
                nl = sum(1 for v in ys if abs(v - cl) < gate)
                nr = sum(1 for v in ys if abs(v - cr) < gate)
                cl, cr = (cl, None) if nl >= nr else (None, cr)
            if cl is None and cr is None:
                continue
            score = sum(1 for v in ys if (cl is not None and abs(v - cl) < gate)
                        or (cr is not None and abs(v - cr) < gate))
            score += 0.5 * (cl is not None and cr is not None)          # prefer both sides on ties
            if best is None or score > best[0] or (score == best[0] and abs(deg) < abs(best[1])):
                best = (score, deg, cl, cr)
        if best is None:
            return
        _, deg, cl, cr = best
        self.m = math.tan(math.radians(deg))
        if cl is not None and cr is not None:
            self.p['alley_width'] = cl - cr
        elif cl is not None:
            cr = cl - w0
        else:
            cl = cr + w0
        self.c_left, self.c_right = cl, cr

    def _initial_guess(self, box):
        """No previous lines to go on: try headings ±30° and centre offsets ±alley_width/2
        and keep the pair of parallel lines that the most points lie close to."""
        w, gate = self.p['alley_width'], self.p['gate'] / 2
        if len(box) < self.p['min_points']:
            return
        best = (-1, 0.0, 0.0)
        for deg in range(-30, 31, 2):
            m = math.tan(math.radians(deg))
            # sideways position of every point relative to a line of this slope through x = 0
            ys = [y - m * x for x, y in box]
            # candidate alley centres: the rover can't stand on a row, so both rows are at
            # least `body_y` - 0.1 m (0.3 m) to the side
            steps = int((w - 2 * (self.p['body_y'] - 0.1)) / 0.05)
            for k in range(-steps // 2, steps // 2 + 1):
                c = k * 0.05                      # candidate alley centre
                cl, cr = c + w / 2, c - w / 2
                score = sum(1 for v in ys if abs(v - cl) < gate or abs(v - cr) < gate)
                # prefer straight and centred when scores tie (deg, c small)
                if score > best[0] or (score == best[0] and abs(deg) + abs(c) < abs(best[1]) + abs(best[2])):
                    best = (score, deg, c)
        _, deg, c = best
        self.m = math.tan(math.radians(deg))
        self.c_left, self.c_right = c + w / 2, c - w / 2

    def row_ended(self, est):
        """Neither row continues ahead of the rover any more."""
        return est.ahead_left < self.p['end_x'] and est.ahead_right < self.p['end_x']
