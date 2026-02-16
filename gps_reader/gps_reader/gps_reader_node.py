#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
import serial

class GPSReader(Node):
    def __init__(self):
        super().__init__('gps_reader')
        self.pub = self.create_publisher(NavSatFix, 'fix', 10)
        try:
            self.serial = serial.Serial('/dev/ttyACM0', 9600, timeout=1)
            self.get_logger().info("Connected to /dev/ttyACM0")
        except Exception as e:
            self.get_logger().error(f"Serial open failed: {e}")
            self.serial = None
        self.timer = self.create_timer(1.0, self.read_line)

    def read_line(self):
        if not self.serial:
            return
        line = self.serial.readline().decode(errors='replace').strip()
        if line.startswith('$GPGGA'):
            parts = line.split(',')
            if len(parts) > 6 and parts[6] == '1':
                msg = NavSatFix()
                msg.latitude = float(parts[2][:2]) + float(parts[2][2:]) / 60
                if parts[3] == 'S': msg.latitude *= -1
                msg.longitude = float(parts[4][:3]) + float(parts[4][3:]) / 60
                if parts[5] == 'W': msg.longitude *= -1
                self.pub.publish(msg)
                self.get_logger().info(
                    f"GPS Fix → lat {msg.latitude:.6f}, lon {msg.longitude:.6f}")
            else:
                self.get_logger().info("No GPS fix yet…")

def main(args=None):
    rclpy.init(args=args)
    node = GPSReader()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
