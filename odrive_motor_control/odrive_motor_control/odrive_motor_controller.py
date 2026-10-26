#!/usr/bin/env python3
"""
Field Friend ODrive Driver — Corrected Kinematics + Diagnostic Mode
=====================================================================

KNOWN BUGS FIXED vs previous version:
  1. MIN_WHEEL_SPEED clamp was overriding angular velocity, killing all turns
  2. Axis state logic was inconsistent (checking 5 vs 8)
  3. No way to diagnose which axis is which / which direction is correct
  4. Duplicate main() function

NEW FEATURES:
  - Built-in ODrive diagnostic tool (run with --diagnose flag)
  - Per-axis direction parameters (no more guessing polarities)
  - Correct kinematics: linear (m/s) + angular (rad/s) → turns/s per wheel
  - Stiction clamp ONLY applied when total speed is non-zero (doesn't kill turns)
  - Step-based teleop with auto-stop watchdog
  - Clean shutdown on Ctrl+C

USAGE:
  Normal mode:
    ros2 run <pkg> field_friend_driver

  Diagnostic mode (run this FIRST to find correct axis/polarity settings):
    python3 field_friend_driver.py --diagnose

TELEOP (in separate terminal):
  ros2 run teleop_twist_keyboard teleop_twist_keyboard

KEY BINDINGS (teleop_twist_keyboard):
  i     = forward
  ,     = backward
  j     = turn left (counter-clockwise)
  l     = turn right (clockwise)
  u/o   = forward + turn
  m/.   = backward + turn
  k     = STOP
  q/z   = increase/decrease all speeds
  w/x   = increase/decrease linear speed only
  e/c   = increase/decrease angular speed only
"""

import sys
import time
import math
import threading
import argparse

# ── ODrive ────────────────────────────────────────────────────────────────────
try:
    import odrive
    from odrive.enums import *
    ODRIVE_AVAILABLE = True
except ImportError:
    ODRIVE_AVAILABLE = False

# ── ROS2 (only imported when not in --diagnose mode) ─────────────────────────
ROS_AVAILABLE = False
try:
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Twist, TransformStamped
    from std_msgs.msg import Bool
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import BatteryState
    ROS_AVAILABLE = True
except ImportError:
    pass


# =============================================================================
# ODrive Diagnostic Tool
# =============================================================================

def run_diagnostic():
    """
    Interactive diagnostic to find correct axis assignments and polarities.
    Run this ONCE before using the ROS driver to figure out your settings.
    """
    print("\n" + "="*60)
    print("  FIELD FRIEND ODrive Diagnostic Tool")
    print("="*60)
    print("\nConnecting to ODrive...")

    if not ODRIVE_AVAILABLE:
        print("ERROR: odrive Python library not installed.")
        print("  pip install odrive")
        return

    try:
        odrv = odrive.find_any(timeout=15)
        for ax in (odrv.axis0, odrv.axis1):  # fw 0.5.1 has no clear_errors()
            ax.error = 0
            ax.motor.error = 0
            ax.encoder.error = 0
            ax.controller.error = 0
        print(f"Connected! ODrive serial: {odrv.serial_number}\n")
    except Exception as e:
        print(f"ERROR connecting to ODrive: {e}")
        return

    def enable_axis(axis):
        if axis.current_state != 8:
            axis.requested_state = 8
            time.sleep(0.5)

    def disable_all():
        try:
            odrv.axis0.controller.input_vel = 0.0
            odrv.axis1.controller.input_vel = 0.0
            time.sleep(0.2)
            odrv.axis0.requested_state = 1
            odrv.axis1.requested_state = 1
        except:
            pass

    SPEED = 1.5  # turns/s for testing

    print("STEP 1: Identify which axis is LEFT and which is RIGHT")
    print("-"*50)
    print("Make sure the robot is on blocks / wheels can spin freely!")
    input("\nPress ENTER to spin AXIS 0 forward (positive velocity)...")
    try:
        enable_axis(odrv.axis0)
        odrv.axis0.controller.input_vel = SPEED
        time.sleep(2.0)
        odrv.axis0.controller.input_vel = 0.0
    except Exception as e:
        print(f"Error: {e}")

    axis0_side = input("Which wheel spun? Type 'left' or 'right': ").strip().lower()

    print(f"\nAxis 0 = {axis0_side.upper()} wheel")
    if axis0_side == 'left':
        print("→ axis1 = RIGHT wheel")
    else:
        print("→ axis1 = LEFT wheel")

    print("\nSTEP 2: Identify correct polarity for FORWARD motion")
    print("-"*50)
    print("For the robot to move FORWARD:")
    print("  - Left wheel must spin FORWARD  (positive = forward for left)")
    print("  - Right wheel must spin BACKWARD (positive = backward for right)")
    print("  (This is because the motors face opposite directions)")

    input("\nPress ENTER to check direction of AXIS 0 positive spin...")
    print("(Wheel should be spinning - note which direction it goes)")
    try:
        enable_axis(odrv.axis0)
        odrv.axis0.controller.input_vel = SPEED
        time.sleep(2.0)
        odrv.axis0.controller.input_vel = 0.0
    except Exception as e:
        print(f"Error: {e}")

    axis0_dir = input("Did axis0 positive velocity spin the wheel FORWARD (as if robot moves forward)? [y/n]: ").strip().lower()

    input("\nPress ENTER to check direction of AXIS 1 positive spin...")
    try:
        enable_axis(odrv.axis1)
        odrv.axis1.controller.input_vel = SPEED
        time.sleep(2.0)
        odrv.axis1.controller.input_vel = 0.0
    except Exception as e:
        print(f"Error: {e}")

    axis1_dir = input("Did axis1 positive velocity spin the wheel FORWARD (as if robot moves forward)? [y/n]: ").strip().lower()

    print("\nSTEP 3: Test pure rotation")
    print("-"*50)
    input("Press ENTER to test LEFT rotation (counter-clockwise from above)...")
    print("Left wheel should go BACKWARD, right wheel should go FORWARD")
    try:
        enable_axis(odrv.axis0)
        enable_axis(odrv.axis1)
        odrv.axis0.controller.input_vel = -SPEED
        odrv.axis1.controller.input_vel = SPEED
        time.sleep(2.0)
        odrv.axis0.controller.input_vel = 0.0
        odrv.axis1.controller.input_vel = 0.0
    except Exception as e:
        print(f"Error: {e}")

    rotation_ok = input("Did the robot (or wheels) rotate LEFT (counter-clockwise)? [y/n]: ").strip().lower()

    disable_all()

    # ── Compute recommended settings ─────────────────────────────────────────
    print("\n" + "="*60)
    print("  DIAGNOSTIC RESULTS")
    print("="*60)

    # Axis assignment
    if axis0_side == 'left':
        left_axis  = 'axis0'
        right_axis = 'axis1'
    else:
        left_axis  = 'axis1'
        right_axis = 'axis0'

    # Polarity: for forward motion, left wheel needs POSITIVE and right needs NEGATIVE
    # If axis0 positive = forward and axis0 is left → polarity +1
    # If axis0 positive = forward and axis0 is right → polarity -1 (we want backward for forward robot motion)

    if axis0_side == 'left':
        left_polarity  = 1  if axis0_dir == 'y'  else -1
        right_polarity = -1 if axis1_dir == 'y'  else  1
    else:
        right_polarity = -1 if axis0_dir == 'y'  else  1
        left_polarity  = 1  if axis1_dir == 'y'  else -1

    print(f"\nIn your driver, set these values:")
    print(f"  LEFT_AXIS      = 'axis0' if axis0={left_axis.replace('axis','')} else adjust")
    print(f"  LEFT_AXIS      = '{left_axis}'")
    print(f"  RIGHT_AXIS     = '{right_axis}'")
    print(f"  LEFT_POLARITY  = {left_polarity}")
    print(f"  RIGHT_POLARITY = {right_polarity}")

    if rotation_ok != 'y':
        print("\n⚠️  Rotation test failed — axes may still be swapped.")
        print("   Try swapping LEFT_AXIS and RIGHT_AXIS in the driver.")

    print("\nCopy these into FieldFriendODriveDriver.__init__():")
    print(f"""
    self.LEFT_AXIS     = 0  # {'axis0' == left_axis}  ← set 0 if axis0 is left, 1 if axis1 is left
    self.RIGHT_AXIS    = 1  # opposite of left
    self.LEFT_POLARITY  = {left_polarity}
    self.RIGHT_POLARITY = {right_polarity}
""")

    print("Diagnostic complete.\n")


# =============================================================================
# ROS2 Driver Node
# =============================================================================

class FieldFriendODriveDriver(Node):
    """
    Corrected Field Friend ODrive driver with:
      - Fixed differential drive kinematics
      - Stiction clamp that does NOT kill turning
      - Step-based teleop with watchdog auto-stop
      - Emergency stop support
    """

    # ── Defaults; each can be overridden as a ROS parameter of the same name in lower case ──
    # Measured 2026-10-21 (Hall mode, 67 pole pairs): forward = axis0 positive, axis1 negative.
    # Which axis is the LEFT track is not verified yet — if turns come out mirrored, swap
    # left_axis/right_axis AND the two polarities.
    LEFT_AXIS      = 0      # ODrive axis index for LEFT  wheel (0 or 1)
    RIGHT_AXIS     = 1      # ODrive axis index for RIGHT wheel (0 or 1)
    LEFT_POLARITY  =  1     # +1 or -1 — flip if left  wheel goes wrong direction
    RIGHT_POLARITY = -1     # +1 or -1 — flip if right wheel goes wrong direction

    # ── Physical robot parameters ─────────────────────────────────────────────
    WHEEL_BASE     = 0.47   # metres — track spacing from Zauberzeug's original Lizard config (wheels.width)
    WHEEL_RADIUS   = 0.081  # metres — effective radius, calibrated by driving 25 cm (sprocket disc 9.5 cm; was 0.15)

    # ── Velocity limits ───────────────────────────────────────────────────────
    MAX_WHEEL_SPEED = 0.8   # turns/s — hard clamp (≈0.41 m/s with r = 0.081 m); ODrive vel_limit is 1.2
    MIN_WHEEL_SPEED = 0.0   # turns/s — stiction clamp disabled; the ODrive velocity
                             # integrator already pushes through static friction

    # ── Step-teleop / watchdog ────────────────────────────────────────────────
    IDLE_TIMEOUT = 0.5      # seconds without a /cmd_vel → auto-stop

    def __init__(self):
        super().__init__('field_friend_odrive_driver')

        # ROS parameters (fall back to the class defaults above)
        for name in ('LEFT_AXIS', 'RIGHT_AXIS', 'LEFT_POLARITY', 'RIGHT_POLARITY',
                     'WHEEL_BASE', 'WHEEL_RADIUS', 'MAX_WHEEL_SPEED',
                     'MIN_WHEEL_SPEED', 'IDLE_TIMEOUT'):
            default = getattr(self, name)
            value = self.declare_parameter(name.lower(), default).value
            setattr(self, name, type(default)(value))

        # Internal state
        self.e_stop_active   = False
        self._motors_running = False
        self._last_cmd_time  = 0.0
        self._lock           = threading.Lock()
        self._io_lock        = threading.RLock()  # serialises all ODrive USB access
        self._last_clear     = {}                 # axis name -> time of last automatic error clear
        self._running        = True

        # Odometry state (odom frame = where the driver was started)
        self._x = self._y = self._theta = 0.0
        self._prev_turns = None

        # Connect to ODrive
        self.odrv = None
        self.get_logger().info("Connecting to ODrive...")
        try:
            self.odrv = odrive.find_any(timeout=15)
            # Firmware 0.5.1 has no clear_errors(); reset the error fields per axis
            for ax in (self.odrv.axis0, self.odrv.axis1):
                ax.error = 0
                ax.motor.error = 0
                ax.encoder.error = 0
                ax.controller.error = 0
            self.get_logger().info(
                f"ODrive connected.\n"
                f"  LEFT_AXIS={self.LEFT_AXIS}  RIGHT_AXIS={self.RIGHT_AXIS}\n"
                f"  LEFT_POLARITY={self.LEFT_POLARITY}  RIGHT_POLARITY={self.RIGHT_POLARITY}\n"
                f"  Wheel base={self.WHEEL_BASE}m  radius={self.WHEEL_RADIUS}m\n"
                f"  Idle timeout={self.IDLE_TIMEOUT}s"
            )
        except Exception as e:
            self.get_logger().error(f"ODrive connection failed: {e}")

        # ROS subscriptions
        self.create_subscription(Twist, '/cmd_vel',        self._cmd_callback,    10)
        self.create_subscription(Bool,  '/emergency_stop', self._estop_callback,  10)

        # Odometry: /odom (nav_msgs/Odometry) + optional odom→base_link TF, 20 Hz
        self._odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self._tf = None
        if self.declare_parameter('publish_tf', True).value:
            try:
                from tf2_ros import TransformBroadcaster
                self._tf = TransformBroadcaster(self)
            except ImportError:
                self.get_logger().warn("tf2_ros not available — publishing /odom without TF")
        self.create_timer(0.05, self._odom_update)

        # Battery: voltage measured by the ODrive on its DC bus → /battery (1 Hz)
        self._battery_pub = self.create_publisher(BatteryState, '/battery', 10)
        self.create_timer(1.0, self._battery_update)

        # Watchdog thread
        self._watchdog = threading.Thread(target=self._watchdog_loop, daemon=True)
        self._watchdog.start()

    # =========================================================================
    # Callbacks
    # =========================================================================

    def _estop_callback(self, msg: Bool):
        was_active = self.e_stop_active
        self.e_stop_active = msg.data
        # Act on the transition only: the bridge repeats the state at 20 Hz, and sending
        # "idle" to the ODrive 20x per second floods its USB link.
        if self.e_stop_active and not was_active:
            self.get_logger().error("EMERGENCY STOP – motors idle")
            self._idle_axes()
        elif was_active and not self.e_stop_active:
            self.get_logger().info("E-stop released")

    def _cmd_callback(self, msg: Twist):
        if self.e_stop_active or self.odrv is None:
            return

        v = msg.linear.x    # m/s
        w = msg.angular.z   # rad/s

        # Explicit stop ('k' key in teleop sends all zeros)
        if abs(v) < 0.001 and abs(w) < 0.001:
            self._stop_motors()
            return

        # Refresh watchdog timer
        with self._lock:
            self._last_cmd_time = time.time()

        # ── Differential drive kinematics ─────────────────────────────────────
        #
        #   Standard diff-drive:
        #     v_left  = v - (w * L / 2)    [m/s]
        #     v_right = v + (w * L / 2)    [m/s]
        #
        #   Convert m/s → turns/s:
        #     turns/s = (m/s) / (2 * pi * R)
        #
        circumference = 2.0 * math.pi * self.WHEEL_RADIUS

        v_left_ms  = v - (w * self.WHEEL_BASE / 2.0)
        v_right_ms = v + (w * self.WHEEL_BASE / 2.0)

        v_left_ts  = v_left_ms  / circumference   # turns/s
        v_right_ts = v_right_ms / circumference   # turns/s

        # ── Stiction clamp (proportional — preserves turn ratio) ──────────────
        #
        #   Instead of snapping each wheel independently (which kills turning),
        #   we scale BOTH wheels up together if the faster one is below minimum.
        #   This preserves the LEFT/RIGHT ratio = preserves the turn.
        #
        max_abs = max(abs(v_left_ts), abs(v_right_ts))
        if 0.0 < max_abs < self.MIN_WHEEL_SPEED:
            scale = self.MIN_WHEEL_SPEED / max_abs
            v_left_ts  *= scale
            v_right_ts *= scale

        # Hard clamp to protect motors
        v_left_ts  = max(-self.MAX_WHEEL_SPEED, min(self.MAX_WHEEL_SPEED, v_left_ts))
        v_right_ts = max(-self.MAX_WHEEL_SPEED, min(self.MAX_WHEEL_SPEED, v_right_ts))

        self._drive(v_left_ts, v_right_ts)

    # =========================================================================
    # Odometry
    # =========================================================================

    # 24 V LiFePO4 (8 cells): resting voltage → state of charge. The curve is flat in the middle,
    # and the voltage sags while driving, so this is a rough indication only.
    LIFEPO4_CURVE = [(20.0, 0.0), (24.0, 0.10), (25.6, 0.30), (26.1, 0.50),
                     (26.4, 0.70), (26.7, 0.90), (27.2, 1.0)]

    def _battery_update(self):
        if self.odrv is None:
            return
        try:
            with self._io_lock:
                voltage = float(self.odrv.vbus_voltage)
        except Exception as e:
            self.get_logger().warn(f"Battery read error: {e}", throttle_duration_sec=10.0)
            return
        curve = self.LIFEPO4_CURVE
        if voltage <= curve[0][0]:
            fraction = 0.0
        elif voltage >= curve[-1][0]:
            fraction = 1.0
        else:
            for (v0, p0), (v1, p1) in zip(curve, curve[1:]):
                if v0 <= voltage <= v1:
                    fraction = p0 + (p1 - p0) * (voltage - v0) / (v1 - v0)
                    break
        msg = BatteryState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.voltage = voltage
        msg.percentage = fraction
        msg.present = True
        msg.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LIFE
        self._battery_pub.publish(msg)

    def _odom_update(self):
        """Integrate track travel from the Hall-sensor positions and publish /odom."""
        if self.odrv is None:
            return
        try:
            with self._io_lock:
                left_axis  = self._get_axis(self.LEFT_AXIS)
                right_axis = self._get_axis(self.RIGHT_AXIS)
                left_turns  = left_axis.encoder.pos_estimate  * self.LEFT_POLARITY
                right_turns = right_axis.encoder.pos_estimate * self.RIGHT_POLARITY
                left_vel    = left_axis.encoder.vel_estimate  * self.LEFT_POLARITY
                right_vel   = right_axis.encoder.vel_estimate * self.RIGHT_POLARITY
        except Exception as e:
            self.get_logger().warn(f"Odometry read error: {e}", throttle_duration_sec=5.0)
            return

        if self._prev_turns is None:
            self._prev_turns = (left_turns, right_turns)
            return
        d_left_turns  = left_turns  - self._prev_turns[0]
        d_right_turns = right_turns - self._prev_turns[1]
        self._prev_turns = (left_turns, right_turns)

        # A jump of more than 2 turns in 50 ms is impossible — the ODrive was reset
        # and its position restarted from zero. Skip this step.
        if abs(d_left_turns) > 2.0 or abs(d_right_turns) > 2.0:
            self.get_logger().warn("Odometry jump (ODrive reset?) — step ignored")
            return

        circumference = 2.0 * math.pi * self.WHEEL_RADIUS
        d_left  = d_left_turns  * circumference
        d_right = d_right_turns * circumference
        d_center = (d_left + d_right) / 2.0
        d_theta  = (d_right - d_left) / self.WHEEL_BASE

        heading = self._theta + d_theta / 2.0
        self._x += d_center * math.cos(heading)
        self._y += d_center * math.sin(heading)
        self._theta = math.atan2(math.sin(self._theta + d_theta),
                                 math.cos(self._theta + d_theta))

        now = self.get_clock().now().to_msg()
        qz, qw = math.sin(self._theta / 2.0), math.cos(self._theta / 2.0)

        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self._x
        odom.pose.pose.position.y = self._y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x  = (left_vel + right_vel) / 2.0 * circumference
        odom.twist.twist.angular.z = (right_vel - left_vel) * circumference / self.WHEEL_BASE
        self._odom_pub.publish(odom)

        if self._tf is not None:
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = 'odom'
            t.child_frame_id = 'base_link'
            t.transform.translation.x = self._x
            t.transform.translation.y = self._y
            t.transform.rotation.z = qz
            t.transform.rotation.w = qw
            self._tf.sendTransform(t)

    # =========================================================================
    # Watchdog
    # =========================================================================

    def _watchdog_loop(self):
        interval = self.IDLE_TIMEOUT / 5.0
        while self._running:
            time.sleep(interval)
            with self._lock:
                elapsed      = time.time() - self._last_cmd_time
                timed_out    = elapsed >= self.IDLE_TIMEOUT
                still_moving = self._motors_running
            if timed_out and still_moving and not self.e_stop_active:
                self.get_logger().debug(f"Idle {elapsed:.2f}s → auto-stop")
                self._stop_motors()

    # =========================================================================
    # Motor control helpers
    # =========================================================================

    def _get_axis(self, index: int):
        return self.odrv.axis0 if index == 0 else self.odrv.axis1

    def _drive(self, left_turns_s: float, right_turns_s: float):
        """Enable closed-loop on both axes and apply velocities."""
        try:
            with self._io_lock:
                left_axis  = self._get_axis(self.LEFT_AXIS)
                right_axis = self._get_axis(self.RIGHT_AXIS)

                for name, axis in (('left', left_axis), ('right', right_axis)):
                    if axis.current_state != 8:
                        self._enable_axis(name, axis)

                left_axis.controller.input_vel  = left_turns_s  * self.LEFT_POLARITY
                right_axis.controller.input_vel = right_turns_s * self.RIGHT_POLARITY

            with self._lock:
                self._motors_running = True

            self.get_logger().debug(
                f"Drive L:{left_turns_s:.3f} R:{right_turns_s:.3f} turns/s"
            )

        except Exception as e:
            self.get_logger().warn(f"Drive error: {e}")

    # Axis errors that are transient on the ODrive v3.6 and safe to clear automatically:
    # CURRENT_MEASUREMENT_TIMEOUT (0x08) and its consequence MOTOR_DISARMED (0x20).
    AUTO_CLEAR_AXIS_ERRORS = 0x08 | 0x20

    def _enable_axis(self, name, axis):
        """Request closed loop; report (and for transient errors, clear) ODrive errors."""
        errors = (int(axis.error), int(axis.motor.error), int(axis.encoder.error), int(axis.controller.error))
        if any(errors):
            now = time.time()
            last = self._last_clear.get(name, 0.0)
            transient = errors[0] & ~self.AUTO_CLEAR_AXIS_ERRORS == 0 and not any(errors[1:])
            text = (f"{name} motor refuses closed loop – ODrive errors: axis={hex(errors[0])} "
                    f"motor={hex(errors[1])} encoder={hex(errors[2])} controller={hex(errors[3])}")
            if transient and now - last > 2.0:
                self.get_logger().warn(text + " → transient, clearing and retrying")
                axis.error = 0
                self._last_clear[name] = now
            else:
                self.get_logger().error(text + " → NOT cleared automatically", throttle_duration_sec=2.0)
                return
        axis.requested_state = 8

    def _stop_motors(self):
        """Zero velocity — axes stay in closed-loop (hold position)."""
        if self.odrv is None:
            return
        try:
            with self._io_lock:
                self._get_axis(self.LEFT_AXIS).controller.input_vel  = 0.0
                self._get_axis(self.RIGHT_AXIS).controller.input_vel = 0.0
            with self._lock:
                self._motors_running = False
        except Exception as e:
            self.get_logger().warn(f"Stop error: {e}")

    def _idle_axes(self):
        """Cut power — IDLE state. Used for e-stop only."""
        if self.odrv is None:
            return
        try:
            with self._io_lock:
                self.odrv.axis0.requested_state = 1
                self.odrv.axis1.requested_state = 1
            with self._lock:
                self._motors_running = False
        except Exception as e:
            self.get_logger().warn(f"Idle error: {e}")

    def destroy_node(self):
        self._running = False
        self.get_logger().info("Shutting down...")
        self._stop_motors()
        self._idle_axes()
        super().destroy_node()


# =============================================================================
# Entry point
# =============================================================================

def main(args=None):
    parser = argparse.ArgumentParser(description='Field Friend ODrive Driver')
    parser.add_argument(
        '--diagnose',
        action='store_true',
        help='Run interactive diagnostic to find axis assignments and polarities'
    )
    parsed, remaining = parser.parse_known_args()

    if parsed.diagnose:
        run_diagnostic()
        return

    if not ROS_AVAILABLE:
        print("ERROR: rclpy not found. Source your ROS2 workspace first.")
        sys.exit(1)

    rclpy.init(args=args)
    node = FieldFriendODriveDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()  # Ctrl+C may already have shut the context down


if __name__ == '__main__':
    main()
