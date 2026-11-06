#!/usr/bin/env python3
"""
Plan the alley-by-alley route for a vineyard file, print it, save it, and optionally show it
in the running simulator.

  python3 -m vineyard_nav.plan_route my_vineyard.json -o my_route.json
  python3 -m vineyard_nav.plan_route --from-sim --show       (vineyard + rover position from the simulator)
  ros2 run vineyard_nav plan_route home --outer               (/root/aditya_ws/vineyards/home.json)
"""
import argparse
import json
import sys
import urllib.request

from vineyard_nav import vineyard_file
from vineyard_nav.geo import to_local
from vineyard_nav.route import RouteError, plan_route, to_overlay


def _http(url, body=None):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(url, data=data, headers={'Content-Type': 'application/json'})
    with urllib.request.urlopen(req, timeout=3) as r:
        return json.loads(r.read())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('vineyard', nargs='?', help='vineyard file or name')
    ap.add_argument('-o', '--output', help='write the route JSON here')
    ap.add_argument('--from-sim', action='store_true', help='take vineyard and rover position from the simulator')
    ap.add_argument('--show', action='store_true', help='draw the route in the simulator viewer')
    ap.add_argument('--sim', default='http://localhost:8090', help='simulator address')
    ap.add_argument('--start', nargs=2, type=float, metavar=('LAT', 'LON'), help='rover position')
    ap.add_argument('--outer', action='store_true', help='also drive the lanes outside the first/last row')
    ap.add_argument('--min-width', type=float, help='skip alleys narrower than this (m)')
    ap.add_argument('--headland', type=float, help='entry/exit points this far outside the row ends (m)')
    args = ap.parse_args()

    start = None
    if args.from_sim:
        spec = _http(args.sim + '/spec')
        truth = _http(args.sim + '/state')['truth']
        start = (truth['x'], truth['y'])     # the simulator uses the file origin as its 0,0
    elif args.vineyard:
        spec = vineyard_file.load(vineyard_file.vineyard_path(args.vineyard))
    else:
        ap.error('give a vineyard file or --from-sim')
    if args.start:
        start = to_local(args.start[0], args.start[1], spec['origin']['lat'], spec['origin']['lon'])

    try:
        route = plan_route(spec, start=start, include_outer=args.outer,
                           min_alley_width=args.min_width, headland_offset=args.headland)
    except RouteError as e:
        sys.exit(f'Cannot plan a route: {e}')

    s = route['summary']
    print(f'Vineyard "{route["vineyard"]}": rows run at {route["row_bearing"]}° (A→B), '
          f'{len(route["alleys"])} alleys, {s["alleys"]} to drive, {s["skipped"]} skipped')
    for i, leg in enumerate(route['legs'], 1):
        if leg['type'] == 'alley':
            what = f'alley {leg["alley"]:>2} (rows {leg["between"][0]}|{leg["between"][1]})  {leg["direction"]}'
        elif leg['type'] == 'turn':
            what = f'turn at the {leg["side"]} end'
        else:
            what = 'drive to the first alley'
        print(f'  {i:>3}. {what:<34} {leg["length"]:6.1f} m')
    print(f'Total: {s["alley_metres"]} m in alleys + {s["other_metres"]} m turning/approach, '
          f'{s["turns"]} turns, about {s["minutes"]} min')
    for w in route['warnings']:
        print('  ! ' + w)

    if args.output:
        vineyard_file.save(args.output, route)
        print(f'Route saved: {args.output}')
    if args.show:
        _http(args.sim + '/overlay/route', to_overlay(route))
        print(f'Shown in the viewer: {args.sim}')


if __name__ == '__main__':
    main()
