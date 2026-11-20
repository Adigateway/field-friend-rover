"""
The fake rover driving in the pretend vineyard. No ROS in here, so it runs anywhere.

It behaves like the real Field Friend driver: it takes (v, w) commands like /cmd_vel, clamps
and ramps them with the driver's limits, stops after 0.5 s without a command, stops on
e-stop, and does not drive through solid objects (it stalls and counts a collision).

Sensor callbacks (set them to get data out):
  on_odom(odom)              OdomModel, at odom_rate
  on_gps(lat, lon, quality)  at gps_rate (skipped when there is no fix)
  on_scan(ranges, lidar)     at lidar_rate
"""
import math
import random

from vineyard_sim.sensors import LIDARS, GpsModel, OdomModel

# Limits taken from odrive_motor_controller.py (wheel radius 0.081 m, track spacing 0.47 m):
# 0.8 turns/s → 0.41 m/s; on the spot 0.5 turns/s per track → 1.08 rad/s; 2 turns/s² → 1.0 m/s²
DEFAULTS = {
    'length': 1.0,          # m, rover footprint (estimate, measure the real one)
    'width': 0.6,           # m
    'max_v': 0.41,
    'max_w': 1.08,
    'accel': 1.0,           # m/s²
    'ang_accel': 2.0,       # rad/s²
    'cmd_timeout': 0.5,     # s without a command → stop (driver IDLE_TIMEOUT)
    'gps_mode': 'rtk',
    'gps_rate': 5.0,        # Hz
    'odom_rate': 20.0,      # Hz (driver publishes /odom every 0.05 s)
    'lidar_rate': 10.0,     # Hz
    'lidar': '360',         # '360' (2D, all round) or 'mid70' (Livox Mid-70, 70° cone ahead)
    'lidar_mount': (0.3, 0.0),  # m: LiDAR ahead of the rover centre, and to its left
    'start': None,          # (x, y, yaw) in vineyard metres; None = before the first alley
}


# Sensor / motor faults to test with (set from the viewer: POST /faults). 'ok' = working.
FAULTS = {
    'gps':    {'ok': 'working',
               'off': 'no fix at all (receiver unplugged, no sky)',
               'float': 'RTK stuck in float: ~30 cm and drifting',
               'jump': 'every fix 3 m to the side (bad multipath / wrong base station)'},
    'lidar':  {'ok': 'working',
               'off': 'no scans at all (cable, driver crashed)',
               'blind': 'scans arrive but see nothing (lens covered)',
               'noisy': '30 % of rays missing, 10 cm noise (dust, rain)',
               'half': 'left half blocked (mud, a branch on the sensor)'},
    'odom':   {'ok': 'working',
               'off': 'no /odom messages (motor driver crashed)',
               'frozen': 'messages arrive but never move (encoder fault)',
               'slip': 'wheels slip: 40 % too far, 30 % too much turn (mud)'},
    'motors': {'ok': 'working',
               'slow': 'only half the commanded speed (low battery, heavy ground)',
               'pull': 'one track weaker: pulls to the right'},
}
NO_FAULTS = {k: 'ok' for k in FAULTS}


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


def default_start(world):
    """3 m before the A end of the alley between row 1 and row 2, facing along the rows."""
    ax, ay, bx, by = world.rows[0]
    length = math.hypot(bx - ax, by - ay)
    ux, uy = (bx - ax) / length, (by - ay) / length
    if len(world.rows) > 1:
        cx, cy = (ax + world.rows[1][0]) / 2, (ay + world.rows[1][1]) / 2
    else:
        cx, cy = ax + 1.1 * uy, ay - 1.1 * ux     # 1.1 m to the right of the only row
    return cx - 3.0 * ux, cy - 3.0 * uy, math.atan2(uy, ux)


class Simulation:
    def __init__(self, world, seed=1, **params):
        self.faults = dict(NO_FAULTS)
        unknown = set(params) - set(DEFAULTS)
        if unknown:
            raise TypeError(f'unknown simulation parameters: {sorted(unknown)}')
        self.p = dict(DEFAULTS)
        self.p.update(params)
        self.world = world
        self.seed = seed
        self.on_odom = self.on_gps = self.on_scan = None
        self.reset()

    def reset(self):
        p = self.p
        rng = random.Random(self.seed)
        self.start = p['start'] or default_start(self.world)
        self.x, self.y, self.yaw = self.start
        self.v = self.w = 0.0
        self.t = 0.0
        self.cmd = (0.0, 0.0)
        self.cmd_time = -1e9
        self.cmd_source = None
        self.estop = False
        self.collisions = 0
        self.last_collision = None
        self._contact = None        # (t, x, y) of the last touch
        self.blocked = False
        self.distance = 0.0
        self.gps = GpsModel(random.Random(rng.random()), p['gps_mode'])
        self.gps.hold_float = self.faults['gps'] == 'float'
        self.odom = OdomModel(random.Random(rng.random()))
        self.lidar = LIDARS[p['lidar']](random.Random(rng.random()), mount_x=p['lidar_mount'][0],
                                        mount_y=p['lidar_mount'][1])
        self.last_gps = None        # dict
        self.last_scan = None       # dict
        self._next = {'gps': 0.0, 'odom': 0.0, 'scan': 0.0}
        self.last_odom = None       # (t, x, y, yaw): the last odometry message that went out
        self._jump = None

    def set_lidar(self, model):
        """Swap the LiDAR ('360' or 'mid70') without moving the rover."""
        if model not in LIDARS:
            raise ValueError(f'unknown LiDAR {model!r} (choose from {sorted(LIDARS)})')
        self.p['lidar'] = model
        self.lidar = LIDARS[model](self.lidar.rng, mount_x=self.lidar.mount_x, mount_y=self.lidar.mount_y)
        self.last_scan = None

    def set_fault(self, sensor, mode):
        if sensor not in FAULTS or mode not in FAULTS[sensor]:
            raise ValueError(f'unknown fault {sensor}={mode}')
        self.faults[sensor] = mode
        self.gps.hold_float = self.faults['gps'] == 'float'

    # ── inputs ────────────────────────────────────────────────────────────────
    def set_cmd(self, v, w, source='cmd_vel'):
        self.cmd = (float(v), float(w))
        self.cmd_time = self.t
        self.cmd_source = source

    # ── simulation step ───────────────────────────────────────────────────────
    def step(self, dt):
        p = self.p
        self.t += dt
        active = not self.estop and self.t - self.cmd_time <= p['cmd_timeout']
        tv, tw = self.cmd if active else (0.0, 0.0)
        tv = _clamp(tv, -p['max_v'], p['max_v'])
        tw = _clamp(tw, -p['max_w'], p['max_w'])
        f = self.faults
        if f['motors'] == 'slow':
            tv, tw = 0.5 * tv, 0.5 * tw
        elif f['motors'] == 'pull' and abs(tv) > 0.02:
            tw -= 0.25 * abs(tv)                 # weaker right track: drifts right
        self.v += _clamp(tv - self.v, -p['accel'] * dt, p['accel'] * dt)
        self.w += _clamp(tw - self.w, -p['ang_accel'] * dt, p['ang_accel'] * dt)

        yaw = self.yaw + self.w * dt
        mid = self.yaw + 0.5 * self.w * dt
        x = self.x + self.v * math.cos(mid) * dt
        y = self.y + self.v * math.sin(mid) * dt
        hit = self.world.collides(x, y, yaw, p['length'], p['width'])
        if hit:
            # Pushing against the same thing is one collision: count again only after the
            # rover got clear (15 cm away, or 2 s without touching anything)
            c = self._contact
            if c is None or self.t - c[0] > 2.0 or math.hypot(self.x - c[1], self.y - c[2]) > 0.15:
                self.collisions += 1
                self.last_collision = {'t': round(self.t, 2), 'kind': hit,
                                       'x': round(x, 2), 'y': round(y, 2)}
            self._contact = (self.t, self.x, self.y)
            self.v = self.w = 0.0   # stalled against it: the tracks stop, so the odometry does too
        else:
            self.distance += math.hypot(x - self.x, y - self.y)
            self.x, self.y = x, y
            self.yaw = math.atan2(math.sin(yaw), math.cos(yaw))
        self.blocked = self._contact is not None and self.t - self._contact[0] < 0.3
        if f['odom'] == 'frozen':
            self.odom.update(0.0, 0.0, dt)
        elif f['odom'] == 'slip':
            self.odom.update(1.4 * self.v, 1.3 * self.w, dt)
        else:
            self.odom.update(self.v, self.w, dt)

        if self.t >= self._next['odom']:
            self._next['odom'] = self.t + 1.0 / p['odom_rate']
            if f['odom'] != 'off':
                self.last_odom = (self.t, self.odom.x, self.odom.y, self.odom.yaw)
                if self.on_odom:
                    self.on_odom(self.odom)
        if self.t >= self._next['gps']:
            self._next['gps'] = self.t + 1.0 / p['gps_rate']
            if f['gps'] != 'off':
                self._sample_gps(1.0 / p['gps_rate'])
        if self.t >= self._next['scan']:
            self._next['scan'] = self.t + 1.0 / p['lidar_rate']
            if f['lidar'] != 'off':
                ranges = self._faulty_scan(self.lidar.scan(self.world, self.x, self.y, self.yaw))
                self.last_scan = {'t': self.t, 'pose': (self.x, self.y, self.yaw), 'ranges': ranges}
                if self.on_scan:
                    self.on_scan(ranges, self.lidar)

    def _faulty_scan(self, ranges):
        mode = self.faults['lidar']
        if mode == 'blind':
            return [float('inf')] * len(ranges)
        if mode == 'noisy':
            rng = self.lidar.rng
            return [float('inf') if rng.random() < 0.3 or math.isinf(d) else max(0.15, d + rng.gauss(0.0, 0.1))
                    for d in ranges]
        if mode == 'half':      # rays pointing left (0 .. 180 deg, counter-clockwise from ahead)
            a0, inc = self.lidar.angle_min, self.lidar.increment
            return [float('inf') if 0.0 < a0 + i * inc < math.pi else d for i, d in enumerate(ranges)]
        return ranges

    def _sample_gps(self, dt):
        cover = self.world.canopy_cover(self.x, self.y)
        fix = self.gps.sample(self.x, self.y, cover, dt)
        if fix is None:
            self.last_gps = {'t': self.t, 'fix': False, 'quality': 'none'}
            return
        gx, gy, quality = fix
        if self.faults['gps'] == 'jump':          # a fixed 3 m offset, to the left of the rows
            if self._jump is None:
                ax, ay, bx, by = self.world.rows[0]
                n = math.hypot(bx - ax, by - ay)
                self._jump = (-3.0 * (by - ay) / n, 3.0 * (bx - ax) / n)
            gx, gy = gx + self._jump[0], gy + self._jump[1]
        lat, lon = self.world.to_latlon(gx, gy)
        self.last_gps = {'t': self.t, 'fix': True, 'x': gx, 'y': gy, 'lat': lat, 'lon': lon,
                         'quality': quality, 'error': math.hypot(gx - self.x, gy - self.y)}
        if self.on_gps:
            self.on_gps(lat, lon, quality)

    # ── outputs ───────────────────────────────────────────────────────────────
    def odom_in_world(self):
        """The odometry pose drawn in vineyard coordinates (the odom frame starts at `start`)."""
        sx, sy, syaw = self.start
        c, s = math.cos(syaw), math.sin(syaw)
        o = self.odom
        return sx + c * o.x - s * o.y, sy + s * o.x + c * o.y, syaw + o.yaw

    def state(self):
        """Everything the viewer shows, as JSON-friendly values."""
        r = lambda v, n=3: round(v, n)  # noqa: E731
        ox, oy, oyaw = self.odom_in_world()
        scan = None
        if self.last_scan:
            sx, sy, syaw = self.last_scan['pose']
            scan = {'t': r(self.last_scan['t'], 2), 'pose': [r(sx), r(sy), r(syaw, 4)], 'mount_x': self.lidar.mount_x, 'mount_y': self.lidar.mount_y,
                    'angle_min': self.lidar.angle_min, 'increment': self.lidar.increment,
                    'ranges': [None if math.isinf(d) else r(d) for d in self.last_scan['ranges']]}
        gps = dict(self.last_gps) if self.last_gps else None
        if gps:
            gps = {k: (r(v, 8) if k in ('lat', 'lon') else r(v) if isinstance(v, float) else v)
                   for k, v in gps.items()}
        return {
            't': r(self.t, 2),
            'truth': {'x': r(self.x), 'y': r(self.y), 'yaw': r(self.yaw, 4),
                      'v': r(self.v), 'w': r(self.w)},
            'odom': {'x': r(ox), 'y': r(oy), 'yaw': r(oyaw, 4),
                     'error': r(math.hypot(ox - self.x, oy - self.y))},
            # the last /odom message (stops changing when the odometry fault is 'off')
            'odom_raw': None if self.last_odom is None else
                {'t': r(self.last_odom[0], 2), 'x': r(self.last_odom[1]), 'y': r(self.last_odom[2]),
                 'yaw': r(self.last_odom[3], 4)},
            'faults': dict(self.faults),
            'lidar_model': self.p['lidar'],
            'gps': gps,
            'gps_mode': self.gps.mode,
            'scan': scan,
            'cmd': [r(self.cmd[0]), r(self.cmd[1])],
            'cmd_source': self.cmd_source,
            'cmd_active': self.t - self.cmd_time <= self.p['cmd_timeout'],
            'estop': self.estop,
            'blocked': self.blocked,
            'collisions': self.collisions,
            'last_collision': self.last_collision,
            'distance': r(self.distance, 1),
            'canopy': self.world.canopy_cover(self.x, self.y),
            'footprint': [self.p['length'], self.p['width']],
            'world_version': self.world.version,
        }
