#!/usr/bin/env python3
"""
Livox Mid-70 -> LaserScan, so the navigation can use it like any 2D LiDAR.

The Mid-70 gives a 3D point cloud in a 70.4° cone ahead (non-repetitive rosette scan, about
100,000 points/s). The navigation wants a 2D scan: for each direction, the distance to the
nearest thing at trunk / canopy height. So this node:
  1. keeps the points between `min_height` and `max_height` above the ground (drops the ground,
     grass and the sky; with a 2D LiDAR, grass and slopes show up as fake obstacles),
  2. bins them by direction (0.4° bins over the cone) and keeps the nearest one per bin,
  3. publishes a LaserScan on /scan (empty bin = inf, like a 2D LiDAR that saw nothing).

  ros2 run vineyard_nav livox_to_scan --ros-args -p mount_height:=0.6 -p pitch_deg:=0.0
  (driver: livox_ros2_driver for the Mid-70, PointCloud2 on /livox/lidar, xfer_format 0)

  parameters  input (/livox/lidar), output (/scan), frame_id (laser)
              mount_height (m, LiDAR above the ground), pitch_deg (+ = tilted down)
              min_height / max_height (m above the ground, 0.15 / 1.2)
              bin_deg (0.4), fov_deg (70.4), range_max (30 m)

Then run the mission with laser_x = how far the Mid-70 sits in front of the rover centre.
"""
import math

DEFAULTS = {'mount_height': 0.6, 'pitch_deg': 0.0, 'min_height': 0.15, 'max_height': 1.2,
            'bin_deg': 0.4, 'fov_deg': 70.4, 'range_min': 0.05, 'range_max': 30.0}


def cloud_to_ranges(points, mount_height=0.6, pitch_deg=0.0, min_height=0.15, max_height=1.2,
                    bin_deg=0.4, fov_deg=70.4, range_min=0.05, range_max=30.0):
    """points: (x, y, z) in the LiDAR frame (x ahead, y left, z up). Returns (angle_min,
    increment, ranges) of a LaserScan over the cone. Plain Python, so it can be tested."""
    fov = math.radians(fov_deg)
    beams = int(round(fov_deg / bin_deg))
    inc = fov / beams
    half = fov / 2
    ranges = [math.inf] * beams
    cp, sp = math.cos(math.radians(pitch_deg)), math.sin(math.radians(pitch_deg))
    for x, y, z in points:
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
            continue
        # undo a downward tilt: rotate about y so x is level with the ground
        xl, zl = cp * x + sp * z, -sp * x + cp * z
        h = mount_height + zl                     # height above the ground
        if not min_height <= h <= max_height:
            continue
        d = math.hypot(xl, y)
        if not range_min <= d <= range_max:
            continue
        a = math.atan2(y, xl)
        if not -half <= a < half:
            continue
        i = min(beams - 1, int((a + half) / inc))
        if d < ranges[i]:
            ranges[i] = d
    return -half, inc, ranges


def cloud_to_ranges_np(xyz, mount_height=0.6, pitch_deg=0.0, min_height=0.15, max_height=1.2,
                       bin_deg=0.4, fov_deg=70.4, range_min=0.05, range_max=30.0):
    """Same as cloud_to_ranges, with numpy (xyz: N x 3 array). ~100x faster: a Mid-70 frame
    has 10,000 points, too many for a plain Python loop on a Jetson Nano at 10 Hz."""
    import numpy as np
    fov = math.radians(fov_deg)
    beams = int(round(fov_deg / bin_deg))
    inc, half = fov / beams, fov / 2
    xyz = xyz[np.isfinite(xyz).all(axis=1)]
    cp, sp = math.cos(math.radians(pitch_deg)), math.sin(math.radians(pitch_deg))
    x, y, z = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    xl, zl = cp * x + sp * z, -sp * x + cp * z
    h = mount_height + zl
    d = np.hypot(xl, y)
    a = np.arctan2(y, xl)
    keep = (h >= min_height) & (h <= max_height) & (d >= range_min) & (d <= range_max) & (a >= -half) & (a < half)
    i = np.minimum(beams - 1, ((a[keep] + half) / inc).astype(int))
    ranges = np.full(beams, np.inf)
    np.minimum.at(ranges, i, d[keep])
    return -half, inc, ranges.tolist()


def cloud_xyz(msg):
    """x, y, z of a PointCloud2 (float32 fields) as an N x 3 numpy array, without a Python loop."""
    import numpy as np
    off = {f.name: f.offset for f in msg.fields}
    n = msg.width * msg.height
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(n, msg.point_step)
    out = np.empty((n, 3), dtype=np.float32)
    for k, name in enumerate(('x', 'y', 'z')):
        out[:, k] = raw[:, off[name]:off[name] + 4].copy().view('<f4' if not msg.is_bigendian else '>f4')[:, 0]
    return out


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan, PointCloud2

    class LivoxToScan(Node):
        def __init__(self):
            super().__init__('livox_to_scan')
            from rcl_interfaces.msg import ParameterDescriptor
            dyn = ParameterDescriptor(dynamic_typing=True)          # "1" and "1.0" both work
            self.cfg = {k: float(self.declare_parameter(k, v, dyn).value) for k, v in DEFAULTS.items()}
            self.frame = self.declare_parameter('frame_id', 'laser').value
            self.pub = self.create_publisher(LaserScan, self.declare_parameter('output', '/scan').value, 10)
            topic = self.declare_parameter('input', '/livox/lidar').value
            self.create_subscription(PointCloud2, topic, self._on_cloud, qos_profile_sensor_data)
            self.get_logger().info(f'{topic} -> LaserScan, keeping {self.cfg["min_height"]}-'
                                   f'{self.cfg["max_height"]} m above the ground')

        def _on_cloud(self, msg):
            a0, inc, ranges = cloud_to_ranges_np(cloud_xyz(msg), **self.cfg)
            scan = LaserScan()
            scan.header.stamp = msg.header.stamp
            scan.header.frame_id = self.frame
            scan.angle_min, scan.angle_increment = a0, inc
            scan.angle_max = a0 + inc * (len(ranges) - 1)
            scan.scan_time = 0.1
            scan.range_min, scan.range_max = self.cfg['range_min'], self.cfg['range_max']
            scan.ranges = [float(r) for r in ranges]
            self.pub.publish(scan)

    rclpy.init(args=args)
    node = LivoxToScan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
