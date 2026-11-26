"""
A vineyard route recorded with the rover itself (no vineyard file): GPS waypoints in pairs.

    waypoint 1 = START of alley 1     waypoint 2 = END of alley 1
    waypoint 3 = START of alley 2     waypoint 4 = END of alley 2     ...

For each waypoint the rover stands in the MIDDLE of the alley, level with the end posts of
the two rows (where the rows start or end). The alleys are driven in the recorded order and
direction, so the pairs also say where each headland turn goes (usually the start of the next
alley is at the same end as the end of the previous one, but any order works).

From the pairs this module makes what the Mission (mission.py) needs, so it runs unchanged:

  route  alley legs from `headland_offset` m before the start to `headland_offset` m past the
         end (like route.plan_route), with turn legs in between
  spec   a vineyard spec whose rows are estimated from the alleys: a row lies halfway between
         two neighbouring alleys; beside an alley with no recorded neighbour it lies half an
         alley width away (the median measured width, else `alley_width`). The rows only go
         into the A* map for the headland turns; the LiDAR sees the real ones.

The saved file has the gps_waypoints format ({"waypoints": [{"lat", "lon", "samples"}, ...]})
plus a little more (which alley each point belongs to, GPS quality), in ROUTE_DIR.
"""
import json
import math
import os
import re
import time

from vineyard_nav.geo import to_latlon, to_local
from vineyard_nav.route import RouteError

ROUTE_DIR = '/root/aditya_ws/vineyard_routes'
DEFAULTS = {
    'alley_width': 2.2,        # m between two rows, if no neighbouring alley was recorded
    'headland_offset': 2.0,    # m outside the row ends for the alley entry/exit points
    'min_alley_length': 3.0,   # m between the start and end of an alley
}
PARALLEL = math.cos(math.radians(20))   # alleys closer to parallel than 20 deg can be neighbours


def role(i):
    """Waypoint i (0-based): ('start' | 'end', alley number)."""
    return ('start' if i % 2 == 0 else 'end'), i // 2 + 1


def describe(i):
    r, alley = role(i)
    return f'{r} of alley {alley}'


def _unit(x, y):
    n = math.hypot(x, y)
    return x / n, y / n


def _median(values):
    v = sorted(values)
    return v[len(v) // 2] if len(v) % 2 else 0.5 * (v[len(v) // 2 - 1] + v[len(v) // 2])


def build(waypoints, name='recorded', **settings):
    """waypoints: [{'lat', 'lon', ...}] in pairs (start, end) per alley.
    Returns (spec, route) for Mission / MissionRunner(spec, route=route)."""
    unknown = set(settings) - set(DEFAULTS)
    if unknown:
        raise TypeError(f'unknown settings: {sorted(unknown)}')
    cfg = dict(DEFAULTS)
    cfg.update({k: v for k, v in settings.items() if v is not None})
    if len(waypoints) < 2:
        raise RouteError('need at least 2 waypoints: the start and the end of an alley')
    lat0, lon0 = waypoints[0]['lat'], waypoints[0]['lon']
    pts = [to_local(w['lat'], w['lon'], lat0, lon0) for w in waypoints]
    warnings = []
    if len(pts) % 2:
        warnings.append(f'waypoint {len(pts)} ({describe(len(pts) - 1)}) has no end yet: left out')
    off = cfg['headland_offset']

    # 1. the alleys: centre line from start to end
    alleys = []
    for k in range(len(pts) // 2):
        (sx, sy), (ex, ey) = pts[2 * k], pts[2 * k + 1]
        length = math.hypot(ex - sx, ey - sy)
        if length < cfg['min_alley_length']:
            raise RouteError(f'alley {k + 1}: start and end (waypoints {2 * k + 1} and {2 * k + 2}) are '
                             f'only {length:.1f} m apart')
        u = _unit(ex - sx, ey - sy)
        alleys.append({'id': k + 1, 's': (sx, sy), 'e': (ex, ey), 'u': u, 'n': (-u[1], u[0]),
                       'length': length, 'half': {}})

    # 2. half width on each side: halfway to the nearest neighbouring alley
    for a in alleys:
        for side in (1, -1):                          # 1 = left of the driving direction
            best = None
            for b in alleys:
                if b is a or abs(a['u'][0] * b['u'][0] + a['u'][1] * b['u'][1]) < PARALLEL:
                    continue
                along = [(p[0] - a['s'][0]) * a['u'][0] + (p[1] - a['s'][1]) * a['u'][1] for p in (b['s'], b['e'])]
                if min(max(along), a['length']) - max(min(along), 0.0) < 1.0:
                    continue                          # side by side for less than 1 m
                mx, my = (b['s'][0] + b['e'][0]) / 2, (b['s'][1] + b['e'][1]) / 2
                d = side * ((mx - a['s'][0]) * a['n'][0] + (my - a['s'][1]) * a['n'][1])
                if 0.8 < d < 1.6 * cfg['alley_width'] and (best is None or d < best):
                    best = d
            a['half'][side] = None if best is None else best / 2
    measured = [2 * h for a in alleys for h in a['half'].values() if h]
    width = _median(measured) if measured else cfg['alley_width']
    if measured and abs(width - cfg['alley_width']) > 0.5:
        warnings.append(f'the alleys are {width:.1f} m wide (expected about {cfg["alley_width"]} m): '
                        'is each waypoint in the middle of its alley?')

    # 3. rows beside every alley; one row shared by two neighbours is merged into one
    rows = []
    for a in alleys:
        a['rows'] = {}
        for side in (1, -1):
            h = side * (a['half'][side] or width / 2)
            seg = ((a['s'][0] + h * a['n'][0], a['s'][1] + h * a['n'][1]),
                   (a['e'][0] + h * a['n'][0], a['e'][1] + h * a['n'][1]))
            a['rows'][side] = _add_row(rows, seg)

    def pt(x, y):
        lat, lon = to_latlon(x, y, lat0, lon0)
        return {'x': round(x, 3), 'y': round(y, 3), 'lat': round(lat, 9), 'lon': round(lon, 9)}

    spec_rows = []
    for i, r in enumerate(rows):
        a, b = to_latlon(*r['a'], lat0, lon0), to_latlon(*r['b'], lat0, lon0)
        spec_rows.append({'id': i + 1, 'a': {'lat': a[0], 'lon': a[1]}, 'b': {'lat': b[0], 'lon': b[1]}})
    spec = {'name': name, 'origin': {'lat': lat0, 'lon': lon0}, 'rows': spec_rows, 'source': 'recorded waypoints'}

    # 4. legs: alley, turn, alley, ... in the recorded order
    route_alleys, legs = [], []
    for k, a in enumerate(alleys):
        (sx, sy), (ex, ey), (ux, uy) = a['s'], a['e'], a['u']
        frm, to = pt(sx - off * ux, sy - off * uy), pt(ex + off * ux, ey + off * uy)
        between = [a['rows'][1] + 1, a['rows'][-1] + 1]          # row ids, left and right
        w = (a['half'][1] or width / 2) + (a['half'][-1] or width / 2)
        route_alleys.append({'id': a['id'], 'between': between, 'outer': False, 'width': round(w, 3),
                             'a': frm, 'b': to, 'usable': True, 'reason': None})
        legs.append({'type': 'alley', 'alley': a['id'], 'between': between, 'from': frm, 'to': to,
                     'direction': f'waypoint {2 * k + 1} -> {2 * k + 2}'})
        if k + 1 < len(alleys):
            n = alleys[k + 1]
            legs.append({'type': 'turn', 'side': '', 'from': to,
                         'to': pt(n['s'][0] - off * n['u'][0], n['s'][1] - off * n['u'][1])})
    for leg in legs:
        leg['length'] = round(math.hypot(leg['to']['x'] - leg['from']['x'], leg['to']['y'] - leg['from']['y']), 2)
    in_alleys = sum(a['length'] for a in alleys)
    other = sum(leg['length'] for leg in legs if leg['type'] == 'turn')
    route = {
        'vineyard': name,
        'origin': {'lat': lat0, 'lon': lon0},
        'settings': dict(cfg, alley_width=round(width, 3), source='recorded waypoints'),
        'alleys': route_alleys,
        'legs': legs,
        'warnings': warnings,
        'summary': {'alleys': len(alleys), 'skipped': 0, 'turns': len(alleys) - 1,
                    'alley_metres': round(in_alleys, 1), 'other_metres': round(other, 1),
                    'minutes': round(((in_alleys + other) / 0.3 + (len(alleys) - 1) * 20.0) / 60, 1)},
    }
    return spec, route


def _add_row(rows, seg, merge=0.4):
    """Add a row segment, or merge it into a row already there (parallel, < `merge` m apart).
    Returns the row's index."""
    (ax, ay), (bx, by) = seg
    u = _unit(bx - ax, by - ay)
    mx, my = (ax + bx) / 2, (ay + by) / 2
    for i, r in enumerate(rows):
        (rax, ray), (rbx, rby) = r['a'], r['b']
        ru = _unit(rbx - rax, rby - ray)
        if abs(u[0] * ru[0] + u[1] * ru[1]) < PARALLEL:
            continue
        if abs(-(mx - rax) * ru[1] + (my - ray) * ru[0]) > merge:
            continue
        # union of both along the row, on the line halfway between them
        s = [(px - rax) * ru[0] + (py - ray) * ru[1] for px, py in ((rax, ray), (rbx, rby), (ax, ay), (bx, by))]
        lat = 0.5 * (-(mx - rax) * ru[1] + (my - ray) * ru[0])
        ox, oy = rax - lat * ru[1], ray + lat * ru[0]
        lo, hi = min(s), max(s)
        r['a'], r['b'] = (ox + lo * ru[0], oy + lo * ru[1]), (ox + hi * ru[0], oy + hi * ru[1])
        return i
    rows.append({'a': (ax, ay), 'b': (bx, by)})
    return len(rows) - 1


# ── averaging GPS fixes for one waypoint ─────────────────────────────────────
def average(fixes):
    """fixes: [(lat, lon, quality)] taken while standing still. Returns the waypoint dict."""
    if not fixes:
        raise ValueError('no GPS fixes')
    lat = sum(f[0] for f in fixes) / len(fixes)
    lon = sum(f[1] for f in fixes) / len(fixes)
    spread = max(math.hypot(*to_local(f[0], f[1], lat, lon)) for f in fixes)
    worst = min((f[2] for f in fixes), key=lambda q: QUALITY_RANK.get(q, 0))
    return {'lat': round(lat, 9), 'lon': round(lon, 9), 'samples': len(fixes),
            'spread': round(spread, 3), 'quality': worst}


QUALITY_RANK = {'single': 1, 'rtk_float': 2, 'rtk_fixed': 3}


# ── route files ───────────────────────────────────────────────────────────────
_NAME = re.compile(r'^[A-Za-z0-9_][A-Za-z0-9_. -]{0,59}$')


def check_name(name):
    name = (name or '').strip()
    if name.endswith('.json'):
        name = name[:-5]
    if not _NAME.match(name) or '..' in name:
        raise ValueError('use letters, digits, spaces, - _ . (up to 60 characters)')
    return name


def route_path(route_dir, name):
    return os.path.join(route_dir, check_name(name) + '.json')


def save(route_dir, name, waypoints, settings=None):
    name = check_name(name)
    os.makedirs(route_dir, exist_ok=True)
    wps = []
    for i, w in enumerate(waypoints):
        r, alley = role(i)
        wps.append(dict(w, role=r, alley=alley))
    data = {'name': name, 'kind': 'vineyard_route', 'saved': time.strftime('%Y-%m-%d %H:%M:%S'),
            'settings': settings or {}, 'waypoints': wps}
    path = route_path(route_dir, name)
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        json.dump(data, f, indent=2)
    os.replace(tmp, path)
    return path


def load(route_dir, name):
    with open(route_path(route_dir, name)) as f:
        data = json.load(f)
    wps = data.get('waypoints') or []
    if not all(isinstance(w, dict) and 'lat' in w and 'lon' in w for w in wps):
        raise ValueError(f'{name}: not a route file')
    return data


def list_routes(route_dir):
    out = []
    if not os.path.isdir(route_dir):
        return out
    for fn in sorted(os.listdir(route_dir)):
        if not fn.endswith('.json'):
            continue
        try:
            data = load(route_dir, fn[:-5])
        except (OSError, ValueError):
            continue
        n = len(data['waypoints'])
        out.append({'name': fn[:-5], 'waypoints': n, 'alleys': n // 2, 'saved': data.get('saved')})
    return out


def delete(route_dir, name):
    os.remove(route_path(route_dir, name))
