#!/usr/bin/env python3
"""
Draw the pictures in Simulation/images/ from real simulator runs (plain SVG, no extra packages).

  cd Simulation/vineyard_nav
  PYTHONPATH=../vineyard_sim python3 -m vineyard_nav.make_figures

Every picture is one run of the same code the ROS node runs (MissionRunner), fed only with what
the real rover has (odometry, GPS, LiDAR). The true path is drawn from the simulator.
"""
import math
import os

from vineyard_nav.evaluate import alley_frame, make_sim, run_mission
from vineyard_nav.row_detect import scan_to_points

OUT = os.path.join(os.path.dirname(__file__), '..', '..', 'images')
COLORS = {'calibrate': '#9b59b6', 'approach': '#8e44ad', 'alley': '#1f77b4', 'turn': '#ff7f0e',
          'detour': '#d62728', 'exit': '#7f7f7f', 'start': '#1f77b4'}
LABELS = {'alley': 'row following (LiDAR)', 'turn': 'headland turn (A*)',
          'detour': 'detour round obstacle (A*)', 'exit': 'turn round, back out (skip)',
          'calibrate': 'calibrate heading', 'approach': 'drive to the first alley (A*)'}


class Frame:
    """World metres -> picture pixels, rotated so the rows run left to right."""

    def __init__(self, world, width=900, margin=40, pad=3.0, track=()):
        (self.ox, self.oy), (self.ux, self.uy), _ = alley_frame(world, 0)
        pts = [self.rot(r[0], r[1]) for r in world.rows] + [self.rot(r[2], r[3]) for r in world.rows]
        pts += [self.rot(p[1], p[2]) for p in track]
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        self.x0, self.x1 = min(xs) - pad, max(xs) + pad
        self.y0, self.y1 = min(ys) - pad, max(ys) + pad
        self.s = (width - 2 * margin) / (self.x1 - self.x0)
        self.m = margin
        self.w, self.h = width, int((self.y1 - self.y0) * self.s + 2 * margin)

    def rot(self, x, y):
        dx, dy = x - self.ox, y - self.oy
        return dx * self.ux + dy * self.uy, -dx * self.uy + dy * self.ux

    def __call__(self, x, y):
        a, b = self.rot(x, y)
        return self.m + (a - self.x0) * self.s, self.m + (self.y1 - b) * self.s


def svg(frame, body, title, legend, extra_h=0):
    title, sub = title.split(': ', 1) if ': ' in title else (title, '')
    h = frame.h + 50 + 22 * len(legend) + extra_h
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{frame.w}" height="{h}" '
           f'viewBox="0 0 {frame.w} {h}" font-family="Helvetica, Arial, sans-serif">',
           f'<rect width="{frame.w}" height="{h}" fill="white"/>',
           f'<text x="{frame.m}" y="24" font-size="17" font-weight="bold">{title}</text>',
           f'<text x="{frame.m}" y="44" font-size="14" fill="#444">{sub}</text>',
           '<g transform="translate(0,34)">'] + body + ['</g>']
    y = frame.h + 50
    for color, text, dash in legend:
        d = ' stroke-dasharray="6,4"' if dash else ''
        out.append(f'<line x1="{frame.m}" y1="{y}" x2="{frame.m + 30}" y2="{y}" stroke="{color}" stroke-width="4"{d}/>')
        out.append(f'<text x="{frame.m + 40}" y="{y + 5}" font-size="14">{text}</text>')
        y += 22
    out.append('</svg>')
    return '\n'.join(out)


def draw_world(frame, world, removed=()):
    body = []
    for r in world.rows:
        (x1, y1), (x2, y2) = frame(r[0], r[1]), frame(r[2], r[3])
        body.append(f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="#2e7d32" stroke-width="7" stroke-linecap="round" opacity="0.35"/>')
    for o in world.objects:
        if o is None or o[3] not in ('trunk', 'post', 'obstacle'):
            continue
        x, y = frame(o[0], o[1])
        if o[3] == 'obstacle':
            body.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{max(o[2] * frame.s, 5):.1f}" fill="#c0392b"/>')
        else:
            body.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="1.8" fill="#2e7d32"/>')
    for ox, oy, r in removed:                     # obstacles that were taken away during the run
        x, y = frame(ox, oy)
        body.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{max(r * frame.s, 5):.1f}" fill="none" stroke="#c0392b" stroke-width="2" stroke-dasharray="3,2"/>')
    return body


def draw_path(frame, track, key='true'):
    """track: [(phase, x, y, ex, ey)] -> polylines coloured by phase."""
    body, seg, cur = [], [], None
    for p in track:
        if p[0] != cur and seg:
            body.append(_poly(seg, COLORS.get(cur, '#333')))
            seg = seg[-1:]
        cur = p[0]
        seg.append(frame(p[1], p[2]) if key == 'true' else frame(p[3], p[4]))
    if seg:
        body.append(_poly(seg, COLORS.get(cur, '#333')))
    sx, sy = frame(track[0][1], track[0][2])
    body.append(f'<circle cx="{sx:.1f}" cy="{sy:.1f}" r="7" fill="black"/>'
                f'<text x="{sx + 10:.1f}" y="{sy - 8:.1f}" font-size="14">start</text>')
    return body


def _poly(pts, color, width=3, dash=False):
    d = ' stroke-dasharray="6,4"' if dash else ''
    s = ' '.join(f'{x:.1f},{y:.1f}' for x, y in pts)
    return f'<polyline points="{s}" fill="none" stroke="{color}" stroke-width="{width}" stroke-linejoin="round"{d}/>'


def recorder(track, then=None):
    def tick(sim, runner):
        m = runner.mission
        if m is not None:
            ex, ey, _ = m.est.pose()
            track.append((m.phase, sim.x, sim.y, ex, ey))
        if then:
            then(sim, runner)
    return tick


def legend_for(track):
    seen = []
    for p in track:
        if p[0] in LABELS and p[0] not in seen:
            seen.append(p[0])
    return [(COLORS[k], LABELS[k], False) for k in seen]


def summary(r):
    return (f"{r['alleys_done']}/{r['alleys']} alleys, {r['collisions']} collisions, "
            f"worst distance from the alley centre {r['worst_alley_error'] * 100:.0f} cm, "
            f"{r['distance']:.0f} m in {r['time'] / 60:.1f} min")


def save(name, text):
    os.makedirs(OUT, exist_ok=True)
    with open(os.path.join(OUT, name), 'w') as f:
        f.write(text)
    print('wrote', os.path.normpath(os.path.join(OUT, name)))


def fig_whole_route():
    sim, track = make_sim(1, rows=6, length=25.0), []
    r = run_mission(sim, on_tick=recorder(track))
    f = Frame(sim.world, track=track)
    save('1_whole_route.svg', svg(f, draw_world(f, sim.world) + draw_path(f, track),
                                  'Whole vineyard with RTK GPS: ' + summary(r), legend_for(track)))
    return r


def fig_no_rtk():
    sim, track = make_sim(2, rows=6, length=25.0, gps='single'), []
    r = run_mission(sim, on_tick=recorder(track))
    f = Frame(sim.world, track=track)
    body = draw_world(f, sim.world) + [_poly([f(p[1], p[2]) for p in track], '#1f77b4'),
                                       _poly([f(p[3], p[4]) for p in track], '#ff7f0e', 2, True)]
    save('2_without_rtk.svg', svg(f, body, 'Plain GPS only (no RTK): ' + summary(r),
                                  [('#1f77b4', 'where the rover really drove', False),
                                   ('#ff7f0e', 'where the rover thought it was (odometry + rows + GPS bound)', True)]))
    return r


def fig_obstacles():
    sim, track = make_sim(5, rows=5, length=20.0), []
    (ax, ay), (ux, uy), _ = alley_frame(sim.world, 1)
    person = (ax + 9.0 * ux, ay + 9.0 * uy)
    sim.world.add(*person, 0.25, 'obstacle')
    a0, a1 = sim.world.rows[1], sim.world.rows[2]
    n0 = math.hypot(a0[2] - a0[0], a0[3] - a0[1])
    vx, vy = (a0[2] - a0[0]) / n0, (a0[3] - a0[1]) / n0
    sim.world.add(a1[0] - 3.0 * vx, a1[1] - 3.0 * vy, 0.3, 'obstacle')
    state = {}

    def walks_off(sim, runner):
        m = runner.mission
        if m and m.phase == 'alley' and m.follower.state == 'blocked' and m.follower.obstacles.blocked_for(sim.t) > 8:
            if sim.world.remove_obstacle_near(*person):
                state['t'] = sim.t
    r = run_mission(sim, on_tick=recorder(track, walks_off))
    f = Frame(sim.world, track=track)
    body = draw_world(f, sim.world, removed=[(*person, 0.25)]) + draw_path(f, track)
    px, py = f(*person)
    body.append(f'<text x="{px + 10:.1f}" y="{py - 10:.1f}" font-size="13">person: rover stops, waits, drives on</text>')
    bx, by = f(a1[0] - 3.0 * vx, a1[1] - 3.0 * vy)
    body.append(f'<text x="{bx + 12:.1f}" y="{by + 20:.1f}" font-size="13">box: A* plans round it</text>')
    save('3_obstacles.svg', svg(f, body, 'Person in an alley, box in the headland: ' + summary(r), legend_for(track)))
    return r


def fig_detour():
    sim, track = make_sim(1, rows=3, length=15.0), []
    (ax, ay), (ux, uy), _ = alley_frame(sim.world, 0)
    box = (ax + 7.0 * ux - 0.35 * uy, ay + 7.0 * uy + 0.35 * ux)
    sim.world.add(*box, 0.15, 'obstacle')

    def operator(sim, runner):
        m = runner.mission
        if m and m.question:
            runner.answer('detour')                 # what clicking "Go around" in the viewer does
    r = run_mission(sim, on_tick=recorder(track, operator))
    f = Frame(sim.world, pad=1.5, track=track)
    body = draw_world(f, sim.world) + draw_path(f, track)
    x, y = f(*box)
    body.append(f'<text x="{x - 60:.1f}" y="{y + 30:.1f}" font-size="13">box at the edge of the alley</text>')
    save('4_detour.svg', svg(f, body, 'Blocked in an alley, operator says "go around": ' + summary(r),
                             legend_for(track)))
    return r


def fig_scan():
    """One LiDAR scan in the middle of an alley, seen from above."""
    sim = make_sim(3, rows=4, length=20.0)
    (ax, ay), (ux, uy), _ = alley_frame(sim.world, 1)
    yaw = math.atan2(uy, ux)
    sim.p['start'] = (ax + 8.0 * ux, ay + 8.0 * uy, yaw + math.radians(8))
    sim.reset()
    while not sim.last_scan:
        sim.step(0.02)
    lid = sim.lidar
    pts = scan_to_points(sim.last_scan['ranges'], lid.angle_min, lid.increment, lid.mount_x)
    size, scale = 600, 50.0                       # 12 m x 12 m around the rover, rover facing up
    cx, cy = size / 2, size / 2 + 40

    def P(x, y):                                   # rover frame: x forward, y left
        return cx - y * scale, cy - x * scale
    body = [f'<rect x="0" y="40" width="{size}" height="{size}" fill="#fafafa"/>']
    for x, y in pts:
        if abs(x) < 6 and abs(y) < 6:
            px, py = P(x, y)
            body.append(f'<circle cx="{px:.1f}" cy="{py:.1f}" r="2.2" fill="#1f77b4"/>')
    body.append(f'<polygon points="{cx:.0f},{cy - 22:.0f} {cx - 12:.0f},{cy + 14:.0f} {cx + 12:.0f},{cy + 14:.0f}" fill="black"/>')
    lines = _fit_lines(pts)
    for c in lines:
        (x1, y1), (x2, y2) = P(-6, c[0] - 6 * c[1]), P(6, c[0] + 6 * c[1])
        body.append(f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="#2ca02c" stroke-width="2.5" stroke-dasharray="8,5"/>')
    if len(lines) == 2:
        mid = ((lines[0][0] + lines[1][0]) / 2, lines[0][1])
        (x1, y1), (x2, y2) = P(-6, mid[0] - 6 * mid[1]), P(6, mid[0] + 6 * mid[1])
        body.append(f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="#ff7f0e" stroke-width="3"/>')
    h = size + 40 + 3 * 22 + 20
    legend = [('#1f77b4', 'LiDAR hits (trunks, posts, leaves)'), ('#2ca02c', 'the two rows, fitted as parallel lines'),
              ('#ff7f0e', 'alley centre line the rover steers along')]
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{size}" height="{h}" viewBox="0 0 {size} {h}" font-family="Helvetica, Arial, sans-serif">',
           f'<rect width="{size}" height="{h}" fill="white"/>',
           '<text x="10" y="26" font-size="17" font-weight="bold">One LiDAR scan in an alley (rover = triangle, facing up)</text>'] + body
    y = size + 40 + 25
    for color, text in legend:
        out.append(f'<line x1="10" y1="{y}" x2="40" y2="{y}" stroke="{color}" stroke-width="4"/>'
                   f'<text x="50" y="{y + 5}" font-size="14">{text}</text>')
        y += 22
    save('0_lidar_scan.svg', '\n'.join(out + ['</svg>']))


def _fit_lines(pts):
    """Same idea as row_detect: left and right points, one shared slope, two offsets (y = c + k x)."""
    L = [(x, y) for x, y in pts if -4 < x < 6 and 0.3 < y < 2.5]
    R = [(x, y) for x, y in pts if -4 < x < 6 and -2.5 < y < -0.3]
    if len(L) < 3 or len(R) < 3:
        return []
    mxl, myl = sum(p[0] for p in L) / len(L), sum(p[1] for p in L) / len(L)
    mxr, myr = sum(p[0] for p in R) / len(R), sum(p[1] for p in R) / len(R)
    num = sum((x - mxl) * (y - myl) for x, y in L) + sum((x - mxr) * (y - myr) for x, y in R)
    den = sum((x - mxl) ** 2 for x, _ in L) + sum((x - mxr) ** 2 for x, _ in R)
    k = num / den
    return [(myl - k * mxl, k), (myr - k * mxr, k)]


def main():
    fig_scan()
    for fn in (fig_whole_route, fig_no_rtk, fig_obstacles, fig_detour):
        r = fn()
        print('  ', fn.__name__, r['state'], summary(r))


if __name__ == '__main__':
    main()
