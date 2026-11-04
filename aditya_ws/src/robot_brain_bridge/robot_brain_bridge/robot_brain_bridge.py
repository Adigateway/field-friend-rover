#!/usr/bin/env python3
"""
Bridge between the Zauberzeug Robot Brain (ESP32 running Lizard) and ROS 2.

The Robot Brain's stored Lizard script (see rover_tools/robot_brain_lizard_config_2026-10-23.txt)
prints a status line ~50x per second on its UART (Jetson Nano: /dev/ttyTHS1, 115200 baud):

  core <millis> <lin> <ang> <y_end_l> <y_end_r> <y_idle> <y_pos> <y_alarm>
       <z_end_t> <z_end_b> <z_idle> <z_pos> <z_alarm> <estop_1> <estop_2> <battery_status>@<checksum>

estop_1 / estop_2: 1 = button released (circuit closed), 0 = pressed or cable open.

Publishes:
  /emergency_stop    std_msgs/Bool  true if any button is pressed OR no valid status for `timeout` s
  /robot_brain/estop std_msgs/String  JSON with the raw button levels and link state (for the app)

On start-up it can switch the ESP32 on through the Nano's GPIOs (same values as Zauberzeug's
flash.py "enable" for a Nano: G0 = gpio50 high, EN = gpio216 high).
"""
import json
import os
import time

import rclpy
import serial
from rclpy.node import Node
from std_msgs.msg import Bool, String

FIELDS = ['millis', 'linear', 'angular', 'y_end_l', 'y_end_r', 'y_idle', 'y_pos', 'y_alarm',
          'z_end_t', 'z_end_b', 'z_idle', 'z_pos', 'z_alarm', 'estop_1', 'estop_2', 'battery_status']


def checksum_ok(line: str) -> bool:
    """Lizard appends '@' + two hex digits: XOR of all characters before the '@'."""
    if '@' not in line:
        return True  # lines without checksum are accepted
    body, _, given = line.rpartition('@')
    expected = 0
    for c in body:
        expected ^= ord(c)
    try:
        return int(given[:2], 16) == expected
    except ValueError:
        return False


def write_gpio(path: str, value: str) -> None:
    with open(path, 'w') as f:
        f.write(value)


class RobotBrainBridge(Node):
    def __init__(self):
        super().__init__('robot_brain_bridge')
        port = self.declare_parameter('port', '/dev/ttyTHS1').value
        baud = self.declare_parameter('baud', 115200).value
        self.timeout = float(self.declare_parameter('timeout', 0.5).value)
        if self.declare_parameter('enable_esp', True).value:
            self._enable_esp()

        self.estop_pub = self.create_publisher(Bool, '/emergency_stop', 10)
        self.state_pub = self.create_publisher(String, '/robot_brain/estop', 10)

        self.serial = serial.Serial(port, baud, timeout=0)
        self.buffer = b''
        self.last_status_time = 0.0
        self.levels = {'estop_1': None, 'estop_2': None}
        self.last_active = None
        self.bad_checksums = 0

        self.create_timer(0.02, self._read)      # 50 Hz serial polling
        self.create_timer(0.05, self._publish)   # 20 Hz e-stop heartbeat
        self.get_logger().info(f'Reading Robot Brain on {port} @ {baud}, timeout {self.timeout}s')

    def _enable_esp(self):
        try:
            for pin in ('216', '50'):
                if not os.path.isdir(f'/sys/class/gpio/gpio{pin}'):
                    write_gpio('/sys/class/gpio/export', pin)
                    time.sleep(0.1)
                write_gpio(f'/sys/class/gpio/gpio{pin}/direction', 'out')
            write_gpio('/sys/class/gpio/gpio50/value', '1')   # G0 high: normal boot, not flash mode
            write_gpio('/sys/class/gpio/gpio216/value', '1')  # EN high: ESP32 running
            self.get_logger().info('ESP32 enabled (gpio50=1, gpio216=1)')
        except OSError as e:
            self.get_logger().warn(f'Could not enable ESP32 via GPIO ({e}) – assuming it is already on')

    def _read(self):
        try:
            self.buffer += self.serial.read(self.serial.in_waiting or 1)
        except serial.SerialException as e:
            self.get_logger().error(f'Serial error: {e}', throttle_duration_sec=2.0)
            return
        *lines, self.buffer = self.buffer.split(b'\n')
        for raw in lines:
            line = raw.decode(errors='replace').strip()
            if not line.startswith('core '):
                if line.startswith('error'):
                    self.get_logger().debug(f'Robot Brain: {line}')
                continue
            if not checksum_ok(line):
                self.bad_checksums += 1
                continue
            values = line.split('@')[0].split()[1:]
            if len(values) < len(FIELDS):
                continue
            status = dict(zip(FIELDS, values))
            self.levels = {'estop_1': status['estop_1'] == '1' and 1 or 0,
                           'estop_2': status['estop_2'] == '1' and 1 or 0}
            self.last_status_time = time.monotonic()

    def _publish(self):
        link_ok = (time.monotonic() - self.last_status_time) < self.timeout
        pressed = [name for name, level in self.levels.items() if level == 0]
        active = (not link_ok) or bool(pressed)

        self.estop_pub.publish(Bool(data=active))
        self.state_pub.publish(String(data=json.dumps({
            'active': active, 'link_ok': link_ok, **self.levels, 'bad_checksums': self.bad_checksums})))

        if active != self.last_active:
            reason = 'no data from Robot Brain' if not link_ok else f'pressed: {", ".join(pressed)}'
            if active:
                self.get_logger().warn(f'E-STOP ACTIVE ({reason})')
            else:
                self.get_logger().info('E-stop released')
            self.last_active = active


def main(args=None):
    rclpy.init(args=args)
    node = RobotBrainBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
