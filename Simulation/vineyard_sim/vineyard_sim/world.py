"""
The pretend vineyard: rows of vine trunks and posts, anchors at the row ends, leaves, and
obstacles you drop in.

A vineyard file only stores what can be measured in a real vineyard: the two GPS end points
(A and B) of every vine row. That is the same thing a row recorder on the real rover will
store later. The trunks, posts and leaves are generated from it (seeded, so repeatable).

Everything inside is in local metres (ENU: x = east, y = north) around the file's origin.
Every object is a circle [x, y, radius, kind]; a hash grid of 1 m cells keeps LiDAR ray
casting fast enough in plain Python.

File format (JSON):
  {
    "name": "demo",
    "origin": {"lat": .., "lon": ..},
    "rows": [{"id": 1, "a": {"lat": .., "lon": ..}, "b": {"lat": .., "lon": ..}}, ...],
    "layout": {...optional overrides of DEFAULT_LAYOUT...}
  }
"""
import json
import math
import random

from vineyard_sim.geo import to_latlon, to_local

# Kinds the rover can crash into. Leaves only block the LiDAR (sometimes), not the rover.
SOLID = ('trunk', 'post', 'anchor', 'obstacle', 'wall')

DEFAULT_LAYOUT = {
    'plant_spacing': 1.1,        # m between vines in a row
    'post_spacing': 5.5,         # m between trellis posts
    'trunk_radius': 0.04,
    'post_radius': 0.05,
    'end_post_radius': 0.07,
    'anchor_offset': 1.0,        # m beyond each end post (guy-wire anchor: a hazard when turning)
    'anchor_radius': 0.03,
    'missing_vine_prob': 0.05,   # gaps where a vine died
    'jitter': 0.03,              # m, vines are never planted perfectly in line
    'leaves_per_metre': 8.0,     # leaf clusters at LiDAR height
    'leaf_band': 0.35,           # m, leaves hang this far left/right of the row line
    'leaf_radius_min': 0.015,
    'leaf_radius_max': 0.05,
    'canopy_distance': 1.3,      # m from a row line that counts as "under the canopy" (GPS worse)
}

DEFAULT_LAT, DEFAULT_LON = 50.04565, 10.22114   # the 2026-10-26 test field


def generate_spec(rows=8, length=40.0, row_spacing=2.2, heading=0.0,
                  lat=DEFAULT_LAT, lon=DEFAULT_LON, name='demo'):
    """A rectangular vineyard. `heading` is the compass bearing (deg, 0 = north) from A to B.
    Row 1 starts at (lat, lon); the next rows follow to the right of the driving direction."""
    h = math.radians(heading)
    ux, uy = math.sin(h), math.cos(h)          # along the row
    rx, ry = uy, -ux                           # to the right
    out = []
    for i in range(rows):
        ax, ay = i * row_spacing * rx, i * row_spacing * ry
        bx, by = ax + length * ux, ay + length * uy
        a, b = to_latlon(ax, ay, lat, lon), to_latlon(bx, by, lat, lon)
        out.append({'id': i + 1, 'a': {'lat': a[0], 'lon': a[1]}, 'b': {'lat': b[0], 'lon': b[1]}})
    return {'name': name, 'origin': {'lat': lat, 'lon': lon}, 'rows': out}


def load_spec(path):
    with open(path) as f:
        return json.load(f)


def save_spec(path, spec):
    with open(path, 'w') as f:
        json.dump(spec, f, indent=2)


def ray_circle(ox, oy, dx, dy, cx, cy, r):
    """Distance along the unit ray (o, d) to the circle, or None (also when o is inside it)."""
    ocx, ocy = cx - ox, cy - oy
    tca = ocx * dx + ocy * dy
    d2 = ocx * ocx + ocy * ocy - tca * tca
    r2 = r * r
    if d2 > r2:
        return None
    t0 = tca - math.sqrt(r2 - d2)
    return t0 if t0 >= 0.0 else None


def _segment_hits_box(p0, p1, hx, hy):
    """Does the segment p0-p1 touch the box |x| <= hx, |y| <= hy? (Liang-Barsky clipping)"""
    t0, t1 = 0.0, 1.0
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    for p, q in ((-dx, p0[0] + hx), (dx, hx - p0[0]), (-dy, p0[1] + hy), (dy, hy - p0[1])):
        if p == 0:
            if q < 0:
                return False
        else:
            t = q / p
            if p < 0:
                t0 = max(t0, t)
            else:
                t1 = min(t1, t)
            if t0 > t1:
                return False
    return True


class Vineyard:
    CELL = 1.0  # m, hash grid cell size

    def __init__(self, spec, seed=1):
        self.spec = spec
        self.name = spec.get('name', 'vineyard')
        self.lat0 = spec['origin']['lat']
        self.lon0 = spec['origin']['lon']
        self.layout = dict(DEFAULT_LAYOUT)
        self.layout.update(spec.get('layout', {}))
        self.rows = []                      # (ax, ay, bx, by) in local metres
        for r in spec['rows']:
            ax, ay = to_local(r['a']['lat'], r['a']['lon'], self.lat0, self.lon0)
            bx, by = to_local(r['b']['lat'], r['b']['lon'], self.lat0, self.lon0)
            self.rows.append((ax, ay, bx, by))
        self.objects = []                   # [x, y, r, kind]; removed obstacles become None
        self.grid = {}                      # (ix, iy) -> [object index]
        self.version = 0                    # bumped when obstacles change (viewer re-fetches)
        rng = random.Random(seed)
        for row in self.rows:
            self._plant_row(row, rng)

    # ── building ──────────────────────────────────────────────────────────────
    def _cells(self, x, y, r):
        c = self.CELL
        for ix in range(math.floor((x - r) / c), math.floor((x + r) / c) + 1):
            for iy in range(math.floor((y - r) / c), math.floor((y + r) / c) + 1):
                yield ix, iy

    def add(self, x, y, r, kind):
        i = len(self.objects)
        self.objects.append([x, y, r, kind])
        for cell in self._cells(x, y, r):
            self.grid.setdefault(cell, []).append(i)
        if kind == 'obstacle':
            self.version += 1
        return i

    def remove_obstacle_near(self, x, y, max_dist=0.6):
        best, best_d = None, max_dist
        for i, o in enumerate(self.objects):
            if o is not None and o[3] == 'obstacle':
                d = math.hypot(o[0] - x, o[1] - y) - o[2]
                if d < best_d:
                    best, best_d = i, d
        if best is None:
            return False
        o = self.objects[best]
        for cell in self._cells(o[0], o[1], o[2]):
            self.grid[cell].remove(best)
        self.objects[best] = None
        self.version += 1
        return True

    def _plant_row(self, row, rng):
        L = self.layout
        ax, ay, bx, by = row
        length = math.hypot(bx - ax, by - ay)
        ux, uy = (bx - ax) / length, (by - ay) / length
        nx, ny = -uy, ux

        def at(s, lateral=0.0):
            return ax + s * ux + lateral * nx, ay + s * uy + lateral * ny

        posts = [0.0]
        s = L['post_spacing']
        while s < length - 0.5 * L['post_spacing']:
            posts.append(s)
            s += L['post_spacing']
        posts.append(length)
        for s in posts:
            r = L['end_post_radius'] if s in (0.0, length) else L['post_radius']
            self.add(*at(s), r, 'post')
        for s in (-L['anchor_offset'], length + L['anchor_offset']):
            self.add(*at(s), L['anchor_radius'], 'anchor')

        s = L['plant_spacing'] / 2
        while s < length:
            if (min(abs(s - p) for p in posts) > 0.2
                    and rng.random() >= L['missing_vine_prob']):
                j = L['jitter']
                self.add(*at(s + rng.uniform(-j, j), rng.uniform(-j, j)), L['trunk_radius'], 'trunk')
            s += L['plant_spacing']

        for _ in range(int(length * L['leaves_per_metre'])):
            self.add(*at(rng.uniform(0, length), rng.uniform(-L['leaf_band'], L['leaf_band'])),
                     rng.uniform(L['leaf_radius_min'], L['leaf_radius_max']), 'leaf')

    # ── queries ───────────────────────────────────────────────────────────────
    def raycast(self, ox, oy, angle, max_range, leaf_hit=None):
        """First object hit by a ray: (distance, kind) or (None, None).
        `leaf_hit()` decides per leaf whether the beam is stopped (leaves have gaps)."""
        dx, dy = math.cos(angle), math.sin(angle)
        c = self.CELL
        ix, iy = math.floor(ox / c), math.floor(oy / c)
        step_x = 1 if dx > 0 else -1
        step_y = 1 if dy > 0 else -1
        inf = float('inf')
        t_max_x = ((ix + (dx > 0)) * c - ox) / dx if dx != 0 else inf
        t_max_y = ((iy + (dy > 0)) * c - oy) / dy if dy != 0 else inf
        t_dx = c / abs(dx) if dx != 0 else inf
        t_dy = c / abs(dy) if dy != 0 else inf

        best, best_kind = max_range, None
        tested = set()
        t_cell = 0.0
        objects, grid = self.objects, self.grid
        while t_cell <= best:
            for i in grid.get((ix, iy), ()):
                if i in tested:
                    continue
                tested.add(i)
                o = objects[i]
                if o is None:
                    continue
                t = ray_circle(ox, oy, dx, dy, o[0], o[1], o[2])
                if t is not None and t < best:
                    if o[3] == 'leaf' and leaf_hit is not None and not leaf_hit():
                        continue
                    best, best_kind = t, o[3]
            if t_max_x < t_max_y:
                t_cell = t_max_x
                t_max_x += t_dx
                ix += step_x
            else:
                t_cell = t_max_y
                t_max_y += t_dy
                iy += step_y
        return (best, best_kind) if best_kind is not None else (None, None)

    def collides(self, x, y, yaw, length, width):
        """Kind of the first solid object overlapping the rover's rectangle, or None."""
        cy, sy = math.cos(yaw), math.sin(yaw)
        hl, hw = length / 2, width / 2
        seen = set()
        for cell in self._cells(x, y, math.hypot(hl, hw)):
            for i in self.grid.get(cell, ()):
                if i in seen:
                    continue
                seen.add(i)
                o = self.objects[i]
                if o is None or o[3] not in SOLID:
                    continue
                lx = cy * (o[0] - x) + sy * (o[1] - y)
                ly = -sy * (o[0] - x) + cy * (o[1] - y)
                px, py = max(-hl, min(hl, lx)), max(-hw, min(hw, ly))
                if math.hypot(lx - px, ly - py) < o[2]:
                    return o[3]
        # Trellis wires run from end post to end post: the row is a wall, even where vines are
        # missing. They are too thin for the LiDAR, so they only exist here.
        for ax, ay, bx, by in self.rows:
            p0 = (cy * (ax - x) + sy * (ay - y), -sy * (ax - x) + cy * (ay - y))
            p1 = (cy * (bx - x) + sy * (by - y), -sy * (bx - x) + cy * (by - y))
            if _segment_hits_box(p0, p1, hl, hw):
                return 'wire'
        return None

    def canopy_cover(self, x, y):
        """1.0 when (x, y) is between or next to vine rows (GPS sky view blocked), else 0.0."""
        reach = self.layout['canopy_distance']
        for ax, ay, bx, by in self.rows:
            length = math.hypot(bx - ax, by - ay)
            ux, uy = (bx - ax) / length, (by - ay) / length
            s = (x - ax) * ux + (y - ay) * uy
            d = abs(-(x - ax) * uy + (y - ay) * ux)
            if 0.0 <= s <= length and d < reach:
                return 1.0
        return 0.0

    def to_latlon(self, x, y):
        return to_latlon(x, y, self.lat0, self.lon0)

    def to_json(self):
        return {
            'name': self.name,
            'origin': {'lat': self.lat0, 'lon': self.lon0},
            'rows': [[round(v, 3) for v in r] for r in self.rows],
            'objects': [[round(o[0], 3), round(o[1], 3), round(o[2], 3), o[3]]
                        for o in self.objects if o is not None],
            'version': self.version,
        }


class Room(Vineyard):
    """Indoors: walls and boxes/chairs instead of vine rows (for corridor tests).
    walls: [(x0, y0, x1, y1)], drawn as a chain of small solid circles the LiDAR sees;
    boxes: [(x, y, r)], e.g. a chair seat ~0.22, a person ~0.25."""

    def __init__(self, walls=(), boxes=(), name='room', lat=DEFAULT_LAT, lon=DEFAULT_LON):
        self.spec = {'name': name, 'origin': {'lat': lat, 'lon': lon}, 'rows': []}
        self.name = name
        self.lat0, self.lon0 = lat, lon
        self.layout = dict(DEFAULT_LAYOUT)
        self.rows = []
        self.objects, self.grid, self.version = [], {}, 0
        for x0, y0, x1, y1 in walls:
            n = max(1, int(math.hypot(x1 - x0, y1 - y0) / 0.1))
            for i in range(n + 1):
                self.add(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n, 0.06, 'wall')
        for x, y, r in boxes:
            self.add(x, y, r, 'post')
