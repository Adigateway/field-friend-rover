"""
Step 2 of the vineyard plan: vineyard file -> route through every alley.

The rover drives in the ALLEYS (the gaps between two vine rows), never on a row. With N rows
there are N-1 alleys, plus optionally the two outer lanes beside the first and last row.

The route goes alley by alley, like mowing a lawn:

    alley 1: A -> B,  turn at the B end,  alley 2: B -> A,  turn at the A end,  alley 3: A -> B ...

Each alley is driven from an ENTRY point to an EXIT point that lie `headland_offset` metres
outside the row ends, so the rover is clear of the end posts and guy-wire anchors before
turning. Turn legs only hold their two end points for now: the actual path around obstacles
comes from the A* planner (step 5).

The rows may be recorded in any order and A/B either way round; they are sorted by their
sideways position and flipped to a common direction first.
"""
import math

from vineyard_nav.geo import to_latlon
from vineyard_nav.vineyard_file import rows_local

DEFAULTS = {
    'min_alley_width': 1.4,     # m between row lines; narrower alleys are skipped (rover 0.6 m + leaves)
    'headland_offset': 2.0,     # m outside the row ends for entry/exit points (anchors are ~1 m out)
    'include_outer': False,     # also drive the lanes outside the first and last row
    'outer_offset': None,       # m from the outer row to its lane (default: half the median alley width)
    'speed': 0.3,               # m/s in the alleys, for the time estimate
    'turn_seconds': 15.0,       # s per headland turn, for the time estimate
}


class RouteError(ValueError):
    pass


def _unit(x, y):
    n = math.hypot(x, y)
    return x / n, y / n


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1]


def plan_route(spec, start=None, **settings):
    """Plan the alley route for a vineyard spec (see vineyard_file).

    start: (x, y) of the rover in the vineyard's local metres, or None. The route then begins
    at whichever end of the first or last alley is nearest, and gets an 'approach' leg."""
    unknown = set(settings) - set(DEFAULTS)
    if unknown:
        raise TypeError(f'unknown route settings: {sorted(unknown)}')
    cfg = dict(DEFAULTS)
    cfg.update({k: v for k, v in settings.items() if v is not None})
    lat0, lon0 = spec['origin']['lat'], spec['origin']['lon']
    warnings = []

    rows = rows_local(spec)
    if not rows or (len(rows) < 2 and not cfg['include_outer']):
        raise RouteError('need at least 2 rows for an alley (or include_outer for a single row)')

    # 1. common driving direction u (A -> B); flip rows that were recorded the other way round
    u0 = _unit(rows[0][3] - rows[0][1], rows[0][4] - rows[0][2])
    fixed, sx, sy = [], 0.0, 0.0
    for rid, ax, ay, bx, by in rows:
        if math.hypot(bx - ax, by - ay) < 1.0:
            raise RouteError(f'row {rid}: A and B are less than 1 m apart')
        d = _unit(bx - ax, by - ay)
        if _dot(d, u0) < 0:
            ax, ay, bx, by = bx, by, ax, ay
            d = (-d[0], -d[1])
        fixed.append({'id': rid, 'a': (ax, ay), 'b': (bx, by), 'd': d})
        sx += d[0]
        sy += d[1]
    u = _unit(sx, sy)
    n = (u[1], -u[0])                    # to the right when looking from A to B
    for r in fixed:
        angle = math.degrees(math.acos(max(-1.0, min(1.0, _dot(r['d'], u)))))
        if angle > 20:
            raise RouteError(f'row {r["id"]} is {angle:.0f}° off the others: wrong A/B point?')
        if angle > 5:
            warnings.append(f'row {r["id"]} is {angle:.0f}° off parallel')

    # 2. sort rows from left to right
    def lateral(r):
        return _dot(((r['a'][0] + r['b'][0]) / 2, (r['a'][1] + r['b'][1]) / 2), n)
    fixed.sort(key=lateral)
    for left, right in zip(fixed, fixed[1:]):
        if lateral(right) - lateral(left) < 0.3:
            raise RouteError(f'rows {left["id"]} and {right["id"]} are less than 0.3 m apart: '
                             'recorded twice?')

    # 3. lanes: (left row, right row, centre at A, centre at B, outermost A/B positions along u)
    lanes = []
    for left, right in zip(fixed, fixed[1:]):
        width = min(_dot((right['a'][0] - left['a'][0], right['a'][1] - left['a'][1]), n),
                    _dot((right['b'][0] - left['b'][0], right['b'][1] - left['b'][1]), n))
        lanes.append({
            'between': [left['id'], right['id']], 'width': width, 'outer': False,
            'ca': ((left['a'][0] + right['a'][0]) / 2, (left['a'][1] + right['a'][1]) / 2),
            'cb': ((left['b'][0] + right['b'][0]) / 2, (left['b'][1] + right['b'][1]) / 2),
            'sa': min(_dot(left['a'], u), _dot(right['a'], u)),
            'sb': max(_dot(left['b'], u), _dot(right['b'], u)),
        })
    if cfg['include_outer']:
        widths = sorted(lane['width'] for lane in lanes) or [2.2]
        off = cfg['outer_offset'] or widths[len(widths) // 2] / 2
        for row, sign, where in ((fixed[0], -1, 0), (fixed[-1], 1, len(lanes))):
            shift = (sign * off * n[0], sign * off * n[1])
            lane = {'between': [row['id'], None] if sign > 0 else [None, row['id']],
                    'width': None, 'outer': True,
                    'ca': (row['a'][0] + shift[0], row['a'][1] + shift[1]),
                    'cb': (row['b'][0] + shift[0], row['b'][1] + shift[1]),
                    'sa': _dot(row['a'], u), 'sb': _dot(row['b'], u)}
            lanes.insert(where if sign < 0 else len(lanes), lane)

    def pt(x, y):
        lat, lon = to_latlon(x, y, lat0, lon0)
        return {'x': round(x, 3), 'y': round(y, 3), 'lat': round(lat, 9), 'lon': round(lon, 9)}

    alleys = []
    for i, lane in enumerate(lanes):
        d = _unit(lane['cb'][0] - lane['ca'][0], lane['cb'][1] - lane['ca'][1])

        def on_centre(s, lane=lane, d=d):
            t = (s - _dot(lane['ca'], u)) / _dot(d, u)
            return lane['ca'][0] + t * d[0], lane['ca'][1] + t * d[1]

        usable, reason = True, None
        if lane['width'] is not None and lane['width'] < cfg['min_alley_width']:
            usable, reason = False, f'only {lane["width"]:.2f} m wide (min {cfg["min_alley_width"]} m)'
            warnings.append(f'alley {i + 1} between rows {lane["between"]} skipped: {reason}')
        alleys.append({
            'id': i + 1, 'between': lane['between'], 'outer': lane['outer'],
            'width': None if lane['width'] is None else round(lane['width'], 3),
            'a': pt(*on_centre(lane['sa'] - cfg['headland_offset'])),
            'b': pt(*on_centre(lane['sb'] + cfg['headland_offset'])),
            'usable': usable, 'reason': reason,
        })

    # 4. order: snake through the usable alleys, starting at the end nearest to the rover
    todo = [a for a in alleys if a['usable']]
    if not todo:
        raise RouteError('no alley is wide enough')
    first_side = 'a'
    if start is not None:
        options = [(todo[0], 'a'), (todo[0], 'b'), (todo[-1], 'a'), (todo[-1], 'b')]
        best = min(options, key=lambda o: math.hypot(o[0][o[1]]['x'] - start[0],
                                                     o[0][o[1]]['y'] - start[1]))
        if best[0] is todo[-1] and len(todo) > 1:
            todo.reverse()
        first_side = best[1]

    legs = []
    if start is not None:
        legs.append({'type': 'approach', 'from': pt(*start), 'to': todo[0][first_side]})
    side = first_side
    for k, alley in enumerate(todo):
        other = 'b' if side == 'a' else 'a'
        legs.append({'type': 'alley', 'alley': alley['id'], 'between': alley['between'],
                     'from': alley[side], 'to': alley[other],
                     'direction': 'A->B' if side == 'a' else 'B->A'})
        if k + 1 < len(todo):
            legs.append({'type': 'turn', 'side': other.upper(),
                         'from': alley[other], 'to': todo[k + 1][other]})
        side = other
    for leg in legs:
        leg['length'] = round(math.hypot(leg['to']['x'] - leg['from']['x'],
                                         leg['to']['y'] - leg['from']['y']), 2)

    in_alleys = sum(leg['length'] for leg in legs if leg['type'] == 'alley')
    other_m = sum(leg['length'] for leg in legs if leg['type'] != 'alley')
    turns = sum(1 for leg in legs if leg['type'] == 'turn')
    return {
        'vineyard': spec.get('name', 'vineyard'),
        'origin': {'lat': lat0, 'lon': lon0},
        'settings': cfg,
        'row_bearing': round(math.degrees(math.atan2(u[0], u[1])) % 360, 1),  # compass, A -> B
        'alleys': alleys,
        'legs': legs,
        'warnings': warnings,
        'summary': {
            'alleys': len(todo), 'skipped': len(alleys) - len(todo), 'turns': turns,
            'alley_metres': round(in_alleys, 1), 'other_metres': round(other_m, 1),
            'minutes': round(((in_alleys + other_m) / cfg['speed'] + turns * cfg['turn_seconds']) / 60, 1),
        },
    }


def to_overlay(route):
    """Route as a simulator viewer overlay (polylines and labelled points)."""
    lines, points = [], []
    visited = 0
    for leg in route['legs']:
        a, b = [leg['from']['x'], leg['from']['y']], [leg['to']['x'], leg['to']['y']]
        if leg['type'] == 'alley':
            visited += 1
            lines.append({'points': [a, b], 'color': 'route', 'width': 3, 'arrow': True})
            points.append({'x': a[0], 'y': a[1], 'color': 'route', 'label': str(visited)})
        else:
            lines.append({'points': [a, b], 'color': 'route2', 'width': 2, 'dash': [6, 5], 'arrow': True})
    for alley in route['alleys']:
        if not alley['usable']:
            lines.append({'points': [[alley['a']['x'], alley['a']['y']], [alley['b']['x'], alley['b']['y']]],
                          'color': 'obstacle', 'width': 1, 'dash': [2, 4]})
    end = route['legs'][-1]['to']
    points.append({'x': end['x'], 'y': end['y'], 'color': 'route', 'label': 'end'})
    return {'lines': lines, 'points': points}


def alley_position(leg, x, y, headland_offset=DEFAULTS['headland_offset']):
    """Where (x, y) is relative to an alley leg of the route, in the driving direction:
    (metres past the row START, metres left of the centre line, row length).
    0 <= along <= row length means between the rows."""
    ax, ay = leg['from']['x'], leg['from']['y']
    bx, by = leg['to']['x'], leg['to']['y']
    n = math.hypot(bx - ax, by - ay)
    ux, uy = (bx - ax) / n, (by - ay) / n
    along = (x - ax) * ux + (y - ay) * uy - headland_offset
    lateral = -(x - ax) * uy + (y - ay) * ux
    return along, lateral, n - 2 * headland_offset


def reverse_leg(leg):
    """The same alley leg driven the other way."""
    out = dict(leg)
    out['from'], out['to'] = leg['to'], leg['from']
    out['direction'] = 'B->A' if leg.get('direction') == 'A->B' else 'A->B'
    return out


def reorder_legs(legs, x, y):
    """Drive the given alley legs starting from (x, y): always go to the nearest free alley end
    next, and drive that alley from there (used after skipping a blocked alley)."""
    todo, out = list(legs), []
    while todo:
        best = None
        for leg in todo:
            for cand in (leg, reverse_leg(leg)):
                d = math.hypot(cand['from']['x'] - x, cand['from']['y'] - y)
                if best is None or d < best[0]:
                    best = (d, leg, cand)
        _, leg, cand = best
        todo.remove(leg)
        out.append(cand)
        x, y = cand['to']['x'], cand['to']['y']
    return out
