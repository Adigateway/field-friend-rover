#!/usr/bin/env python3
import rclpy, os, re, subprocess, json
from rclpy.node import Node
from std_msgs.msg import String

class WifiMonitor(Node):
    def __init__(self):
        super().__init__('wifi_monitor')
        self.pub = self.create_publisher(String, 'wifi/status', 10)
        self.timer = self.create_timer(3.0, self.update)
        self.ifaces = ['wlan0', 'wlan1']
        self.get_logger().info("Wi-Fi Monitor started")

    def ip(self, iface):
        try:
            out = subprocess.check_output(['ip','-o','addr','show',iface],text=True)
            m = re.search(r'inet\s+([\d\.]+)', out)
            return m.group(1) if m else None
        except Exception: return None

    def sig(self, iface):
        try:
            out = subprocess.check_output(['iwconfig',iface],text=True,stderr=subprocess.DEVNULL)
            m = re.search(r'Signal level[=\:]\s*(-?\d+)', out)
            return int(m.group(1)) if m else None
        except Exception: return None

    def state(self, iface):
        f=f'/sys/class/net/{iface}/operstate'
        return open(f).read().strip() if os.path.exists(f) else 'unknown'

    def update(self):
        data={i:{'state':self.state(i),'ip':self.ip(i),'signal':self.sig(i)} for i in self.ifaces}
        msg=String(); msg.data=json.dumps(data)
        self.pub.publish(msg)
        self.get_logger().info(msg.data)

def main(args=None):
    rclpy.init(args=args)
    node=WifiMonitor()
    rclpy.spin(node)
    node.destroy_node(); rclpy.shutdown()

