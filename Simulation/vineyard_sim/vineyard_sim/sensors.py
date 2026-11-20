"""
Sensor models: GPS, wheel odometry and a 2D LiDAR, each with the errors the real ones have.

They are deliberately not perfect. Navigation code that only works with perfect sensors will
fail in the vineyard, so the simulator should fail it first.
"""
import math

# NavSatStatus values, mapped the same way as gps_reader does (RTK fixed and float both -> GBAS)
STATUS_FIX = 0
STATUS_GBAS_FIX = 2
QUALITY_STATUS = {'rtk_fixed': STATUS_GBAS_FIX, 'rtk_float': STATUS_GBAS_FIX, 'single': STATUS_FIX}
# typical accuracy (m) that gps_reader puts into position_covariance for each quality
QUALITY_SIGMA = {'rtk_fixed': 0.02, 'rtk_float': 0.3, 'single': 1.5}

# Per quality: white noise sigma (m), slowly wandering bias sigma (m) and its time constant (s)
GPS_ERROR = {
    'rtk_fixed': (0.015, 0.01, 300.0),
    'rtk_float': (0.08, 0.35, 20.0),
    'single':    (0.30, 1.20, 120.0),
}


class GpsModel:
    """mode 'rtk': fixed (2 cm) in the open, may drop to float (tens of cm, drifting) under the
    canopy and recovers in the open. mode 'single': plain GPS, metre-level drift everywhere."""

    def __init__(self, rng, mode='rtk', float_rate=0.15, recover_rate=0.3, outage_prob=0.02):
        if mode not in ('rtk', 'single'):
            raise ValueError(f'GPS mode must be "rtk" or "single", not {mode!r}')
        self.rng = rng
        self.mode = mode
        self.quality = 'rtk_fixed' if mode == 'rtk' else 'single'
        self.float_rate = float_rate        # 1/s chance to lose the RTK fix under the canopy
        self.recover_rate = recover_rate    # 1/s chance to regain it in the open
        self.outage_prob = outage_prob      # per fix, under the canopy: no fix at all
        self.bias = [0.0, 0.0]
        self.hold_float = False             # fault test: RTK stays in float

    def set_mode(self, mode):
        hold = self.hold_float
        self.__init__(self.rng, mode, self.float_rate, self.recover_rate, self.outage_prob)
        self.hold_float = hold

    def sample(self, x, y, cover, dt):
        """Measured (x, y, quality) for true position (x, y), or None when there is no fix."""
        rng = self.rng
        if self.mode == 'rtk' and self.hold_float:
            self.quality = 'rtk_float'
        elif self.mode == 'rtk':
            if self.quality == 'rtk_fixed' and rng.random() < self.float_rate * dt * cover:
                self.quality = 'rtk_float'
            elif self.quality == 'rtk_float' and cover == 0.0 and rng.random() < self.recover_rate * dt:
                self.quality = 'rtk_fixed'
                # a regained RTK fix is centimetre-accurate at once: the float drift is gone
                self.bias = [rng.gauss(0.0, GPS_ERROR['rtk_fixed'][1]) for _ in range(2)]
        sigma, bias_sigma, tau = GPS_ERROR[self.quality]
        if self.mode == 'single':
            sigma *= 1.0 + cover            # multipath under the leaves
        a = math.exp(-dt / tau)
        k = bias_sigma * math.sqrt(1.0 - a * a)
        self.bias = [b * a + k * rng.gauss(0.0, 1.0) for b in self.bias]
        if cover > 0.0 and rng.random() < self.outage_prob:
            return None
        return (x + self.bias[0] + rng.gauss(0.0, sigma),
                y + self.bias[1] + rng.gauss(0.0, sigma),
                self.quality)


class OdomModel:
    """Wheel odometry in its own frame (starts at 0, 0, 0 like the real driver).
    Tracked robots skid when turning, so the measured turn rate is biased (default +8 %)."""

    def __init__(self, rng, scale=None, yaw_scale=None, yaw_bias=None, noise=0.005):
        self.rng = rng
        self.scale = scale if scale is not None else 1.0 + rng.gauss(0.0, 0.01)
        self.yaw_scale = yaw_scale if yaw_scale is not None else 1.08 + rng.gauss(0.0, 0.02)
        self.yaw_bias = yaw_bias if yaw_bias is not None else rng.gauss(0.0, 0.002)
        self.noise = noise
        self.x = self.y = self.yaw = 0.0
        self.v = self.w = 0.0

    def update(self, v_true, w_true, dt):
        if abs(v_true) < 1e-4 and abs(w_true) < 1e-4:
            self.v = self.w = 0.0           # standing still: the encoders do not move
        else:
            self.v = v_true * self.scale + self.rng.gauss(0.0, self.noise)
            self.w = w_true * self.yaw_scale + self.yaw_bias + self.rng.gauss(0.0, self.noise)
        mid = self.yaw + 0.5 * self.w * dt
        self.x += self.v * math.cos(mid) * dt
        self.y += self.v * math.sin(mid) * dt
        self.yaw = math.atan2(math.sin(self.yaw + self.w * dt), math.cos(self.yaw + self.w * dt))


class Lidar:
    """360° 2D LiDAR. Ranges follow ROS LaserScan: counter-clockwise from angle_min,
    +inf where nothing was hit."""

    def __init__(self, rng, beams=360, range_min=0.15, range_max=12.0, noise=0.01,
                 dropout=0.01, leaf_hit_prob=0.4, mount_x=0.3, mount_y=0.0):
        self.rng = rng
        self.beams = beams
        self.angle_min = -math.pi
        self.increment = 2.0 * math.pi / beams
        self.range_min = range_min
        self.range_max = range_max
        self.noise = noise
        self.dropout = dropout
        self.leaf_hit_prob = leaf_hit_prob
        self.mount_x = mount_x              # m in front of the rover centre
        self.mount_y = mount_y              # m to the left of it (negative = right)

    def origin(self, x, y, yaw):
        """Where the LiDAR is, for a rover at (x, y, yaw)."""
        c, s = math.cos(yaw), math.sin(yaw)
        return x + c * self.mount_x - s * self.mount_y, y + s * self.mount_x + c * self.mount_y

    def scan(self, world, x, y, yaw):
        rng = self.rng
        lx, ly = self.origin(x, y, yaw)

        def leaf_hit():
            return rng.random() < self.leaf_hit_prob

        ranges = []
        for i in range(self.beams):
            d, _ = world.raycast(lx, ly, yaw + self.angle_min + i * self.increment,
                                 self.range_max, leaf_hit)
            if d is None or d < self.range_min or rng.random() < self.dropout:
                ranges.append(float('inf'))
            else:
                ranges.append(max(self.range_min, d + rng.gauss(0.0, self.noise)))
        return ranges


class LivoxMid70(Lidar):
    """Livox Mid-70: a forward-looking cone (70.4°), not a spinning 360° LiDAR. It scans in a
    non-repetitive rosette, so each 0.1 s frame hits different directions (denser in the middle)
    and a fixed direction is not covered in every frame. It gives a 3D point cloud; on the rover
    a converter (vineyard_nav/livox_to_scan.py) keeps the points 0.15-1.2 m above the ground and
    bins them into a LaserScan over the cone. The simulator produces that LaserScan directly:
    `rays` random directions per frame, binned into 0.4° beams (empty beam = inf).
    Range 90 m in the datasheet (10 % reflectivity); 30 m here is plenty and faster."""

    FOV = math.radians(70.4)

    def __init__(self, rng, rays=700, bin_deg=0.4, range_min=0.05, range_max=30.0, noise=0.02,
                 leaf_hit_prob=0.4, mount_x=0.3, mount_y=0.0):
        beams = int(round(math.degrees(self.FOV) / bin_deg))
        super().__init__(rng, beams=beams, range_min=range_min, range_max=range_max, noise=noise,
                         dropout=0.0, leaf_hit_prob=leaf_hit_prob, mount_x=mount_x, mount_y=mount_y)
        self.angle_min = -self.FOV / 2
        self.increment = self.FOV / beams
        self.rays = rays

    def scan(self, world, x, y, yaw):
        rng = self.rng
        lx, ly = self.origin(x, y, yaw)

        def leaf_hit():
            return rng.random() < self.leaf_hit_prob

        half = self.FOV / 2
        ranges = [float('inf')] * self.beams
        for _ in range(self.rays):
            # rosette: about half the points spread evenly, the rest crowd towards the middle
            a = rng.uniform(-half, half) if rng.random() < 0.55 else max(-half, min(half, rng.gauss(0.0, half / 2.5)))
            i = min(self.beams - 1, int((a + half) / self.increment))
            d, _ = world.raycast(lx, ly, yaw + a, self.range_max, leaf_hit)
            if d is not None and d >= self.range_min:
                ranges[i] = min(ranges[i], d + rng.gauss(0.0, self.noise))
        return ranges


LIDARS = {'360': Lidar, 'mid70': LivoxMid70}
