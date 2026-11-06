#!/usr/bin/env python3
"""
Write a vineyard file (rows as GPS A/B end points) for the simulator.

  ros2 run vineyard_sim make_vineyard --rows 10 --length 60 --heading 30 -o big.json
  python3 -m vineyard_sim.make_vineyard --rows 6 -o small.json
"""
import argparse

from vineyard_sim.world import DEFAULT_LAT, DEFAULT_LON, generate_spec, save_spec


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('-o', '--output', default='vineyard.json')
    ap.add_argument('--name', default='demo')
    ap.add_argument('--rows', type=int, default=8)
    ap.add_argument('--length', type=float, default=40.0, help='row length, m')
    ap.add_argument('--row-spacing', type=float, default=2.2, help='m between vine rows')
    ap.add_argument('--heading', type=float, default=0.0, help='row direction A→B, deg from north')
    ap.add_argument('--lat', type=float, default=DEFAULT_LAT, help='A end of row 1')
    ap.add_argument('--lon', type=float, default=DEFAULT_LON)
    args = ap.parse_args()
    spec = generate_spec(args.rows, args.length, args.row_spacing, args.heading,
                         args.lat, args.lon, args.name)
    save_spec(args.output, spec)
    print(f'{args.rows} rows × {args.length} m → {args.output}')


if __name__ == '__main__':
    main()
