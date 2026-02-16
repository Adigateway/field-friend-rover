import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
import odrive
from odrive.enums import *
import math

class FieldFriendFinalDriver(Node):
    def __init__(self):
        super().__init__('field_friend_driver')
        
        # --- CALIBRATION AREA ---
        # Change these to 1 or -1 if the wheels spin the wrong way
        self.LEFT_POLARITY = -1  
        self.RIGHT_POLARITY = 1 
        
        self.L = 0.55 # Wheel base
        self.R = 0.15 # Wheel radius
        self.e_stop_active = False

        self.get_logger().info("Connecting to ODrive...")
        try:
            self.odrv = odrive.find_any(timeout=15)
            self.odrv.clear_errors()
            self.get_logger().info("Connected! Ready for 9-key Teleop.")
        except Exception as e:
            self.get_logger().error(f"ODrive Connection Failed: {e}")

        self.create_subscription(Twist, '/cmd_vel', self.cmd_callback, 10)
        self.create_subscription(Bool, '/emergency_stop', self.e_stop_callback, 10)

    def e_stop_callback(self, msg):
        self.e_stop_active = msg.data
        if self.e_stop_active:
            self.get_logger().error("EMERGENCY STOP!")
            try:
                self.odrv.axis0.requested_state = 1 # IDLE
                self.odrv.axis1.requested_state = 1 # IDLE
            except: pass

    def cmd_callback(self, msg):
        if self.e_stop_active: return

        v = msg.linear.x
        w = msg.angular.z

        # 1. Handle Stop (k key)
        if abs(v) < 0.001 and abs(w) < 0.001:
            try:
                self.odrv.axis0.controller.input_vel = 0.0
                self.odrv.axis1.controller.input_vel = 0.0
            except: pass
            return

        # 2. Differential Drive Math
        v_l = (v - (w * self.L / 2.0)) / (2 * math.pi * self.R)
        v_r = (v + (w * self.L / 2.0)) / (2 * math.pi * self.R)

        # 3. Sensorless "Kick" for Axis 0
        # This prevents the motor from just vibrating when trying to rotate
        if 0 < abs(v_l) < 1.5:
            v_l = 1.5 if v_l > 0 else -1.5

        try:
            # 4. Force States
            if self.odrv.axis0.current_state != 5: self.odrv.axis0.requested_state = 5
            if self.odrv.axis1.current_state != 8: self.odrv.axis1.requested_state = 8

            # 5. Final Output with Polarity Correction
            self.odrv.axis0.controller.input_vel = v_l * self.LEFT_POLARITY
            self.odrv.axis1.controller.input_vel = v_r * self.RIGHT_POLARITY

            # Debugging Output - Check your terminal to see these numbers
            # self.get_logger().info(f"Target L: {v_l:.2f} R: {v_r:.2f}")

        except Exception as e:
            self.get_logger().warn(f"Drive Error: {e}")

def main():
    rclpy.init()
    node = FieldFriendFinalDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()

if __name__ == '__main__':
    main()
