"""
The vineyard file: every vine row as its two GPS end points A and B.

The simulator reads the same format (vineyard_sim.world), so a vineyard recorded with the
real rover can be loaded into the simulator, and a simulated one can be planned like a real one.

  {
    "name": "...",
    "origin": {"lat": .., "lon": ..},
    "rows": [{"id": 1, "a": {"lat": .., "lon": ..}, "b": {"lat": .., "lon": ..}}, ...]
  }

Rows may be in any order and A/B may point either way: the route planner sorts that out.
"""
import json
import math
import os

from vineyard_nav.geo import to_latlon, to_local

VINEYARD_DIR = '/root/aditya_ws/vineyards'


def vineyard_path(name):
    """'home' -> /root/aditya_ws/vineyards/home.json (paths with a / are kept as given)."""
    if os.sep in name:
        return name if name.endswith('.json') else name + '.json'
    return os.path.join(VINEYARD_DIR, name if name.endswith('.json') else name + '.json')


def load(path):
    with open(path) as f:
        return json.load(f)


def save(path, spec):
    d = os.path.dirname(path)
    if d:
        os.makedirs(d, exist_ok=True)
    with open(path, 'w') as f:
        json.dump(spec, f, indent=2)
    return path


def rows_local(spec):
    """[(id, ax, ay, bx, by)] in metres around the file's origin."""
    lat0, lon0 = spec['origin']['lat'], spec['origin']['lon']
    out = []
    for i, r in enumerate(spec['rows']):
        ax, ay = to_local(r['a']['lat'], r['a']['lon'], lat0, lon0)
        bx, by = to_local(r['b']['lat'], r['b']['lon'], lat0, lon0)
        out.append((r.get('id', i + 1), ax, ay, bx, by))
    return out


def build_spec(name, ends, end_offset=0.0):
    """Vineyard spec from recorded row ends [((latA, lonA), (latB, lonB)), ...].

    `end_offset`: the rover was parked this many metres beyond each end post, in line with the
    row (it cannot stand on the post). Both ends are moved inwards by that much."""
    if not ends:
        raise ValueError('no rows recorded')
    lat0, lon0 = ends[0][0]
    rows = []
    for i, (a, b) in enumerate(ends):
        ax, ay = to_local(a[0], a[1], lat0, lon0)
        bx, by = to_local(b[0], b[1], lat0, lon0)
        length = math.hypot(bx - ax, by - ay)
        if length <= 2 * end_offset + 0.5:
            raise ValueError(f'row {i + 1} is only {length:.1f} m long: A and B recorded at the same place?')
        ux, uy = (bx - ax) / length, (by - ay) / length
        a2 = to_latlon(ax + end_offset * ux, ay + end_offset * uy, lat0, lon0)
        b2 = to_latlon(bx - end_offset * ux, by - end_offset * uy, lat0, lon0)
        rows.append({'id': i + 1, 'a': {'lat': a2[0], 'lon': a2[1]}, 'b': {'lat': b2[0], 'lon': b2[1]}})
    return {'name': name, 'origin': {'lat': lat0, 'lon': lon0}, 'rows': rows}
