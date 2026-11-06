#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus
import serial

# Stable device name — /dev/ttyACM* numbers change with USB plug-in order
DEFAULT_PORT = '/dev/serial/by-id/usb-Septentrio_Septentrio_USB_Device_3638167-if02'

# GGA fix quality → NavSatFix status. 0 = no fix (not published).
FIX_STATUS = {
    '1': NavSatStatus.STATUS_FIX,       # GPS fix
    '2': NavSatStatus.STATUS_SBAS_FIX,  # DGPS / SBAS
    '4': NavSatStatus.STATUS_GBAS_FIX,  # RTK fixed
    '5': NavSatStatus.STATUS_GBAS_FIX,  # RTK float
}

# NavSatFix has no status for RTK float, so the typical horizontal accuracy (1 sigma, m) of each
# GGA quality goes into position_covariance. Navigation uses it to tell RTK fixed (cm) from float
# (tens of cm), which matters under the vine canopy.
TYPICAL_SIGMA = {'1': 1.5, '2': 0.8, '4': 0.02, '5': 0.3}


class GPSReader(Node):
    def __init__(self):
        super().__init__('gps_reader')
        port = self.declare_parameter('port', DEFAULT_PORT).value
        self.frame_id = self.declare_parameter('frame_id', 'gps').value
        self.pub = self.create_publisher(NavSatFix, 'fix', 10)
        try:
            self.serial = serial.Serial(port, 115200, timeout=0)
            self.get_logger().info(f"Connected to {port}")
        except Exception as e:
            self.get_logger().error(f"Serial open failed: {e}")
            self.serial = None
        self.buffer = b''
        # Drain everything the receiver sent since the last tick, so data never goes stale
        self.timer = self.create_timer(0.1, self.read_lines)

    def read_lines(self):
        if not self.serial:
            return
        self.buffer += self.serial.read(self.serial.in_waiting or 1)
        *lines, self.buffer = self.buffer.split(b'\n')
        for raw in lines:
            self._handle_line(raw.decode(errors='replace').strip())

    def _handle_line(self, line):
        # $GPGGA (GPS only) or $GNGGA (multi-constellation)
        if not line[3:6] == 'GGA':
            return
        parts = line.split(',')
        if len(parts) < 10:
            return
        quality = parts[6]
        if quality not in FIX_STATUS or not parts[2] or not parts[4]:
            self.get_logger().info("No GPS fix yet…", throttle_duration_sec=5.0)
            return
        msg = NavSatFix()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.status.status = FIX_STATUS[quality]
        msg.status.service = NavSatStatus.SERVICE_GPS
        msg.latitude = float(parts[2][:2]) + float(parts[2][2:]) / 60
        if parts[3] == 'S': msg.latitude *= -1
        msg.longitude = float(parts[4][:3]) + float(parts[4][3:]) / 60
        if parts[5] == 'W': msg.longitude *= -1
        if parts[9]:
            msg.altitude = float(parts[9])
        sigma = TYPICAL_SIGMA[quality]
        msg.position_covariance = [sigma ** 2, 0.0, 0.0, 0.0, sigma ** 2, 0.0, 0.0, 0.0, (2 * sigma) ** 2]
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED
        self.pub.publish(msg)
        self.get_logger().info(
            f"GPS fix (quality {quality}) → lat {msg.latitude:.7f}, lon {msg.longitude:.7f}",
            throttle_duration_sec=1.0)


def main(args=None):
    rclpy.init(args=args)
    node = GPSReader()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
