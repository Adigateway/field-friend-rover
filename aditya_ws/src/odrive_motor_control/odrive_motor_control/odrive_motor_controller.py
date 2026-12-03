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
import json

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
    from std_msgs.msg import Bool, String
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
    IDLE_TIMEOUT = 0.5      # seconds without a /cmd_vel → auto-stop, then hold until released
    GAP_WARN     = 0.25     # s between drive commands that is logged as a stalled connection

    # ── Command loop ──────────────────────────────────────────────────────────
    # /cmd_vel only stores the newest target; a separate loop sends it to the ODrive at a fixed
    # rate. Commands can therefore never queue up and arrive late.
    CONTROL_RATE   = 20.0   # Hz
    # Speed ramp: gentle acceleration AND braking. Hard braking makes the motors feed energy back
    # into the supply (voltage spikes; there is no brake resistor).
    MAX_ACCEL      = 2.0    # turns/s² per track (0 → 0.8 turns/s in 0.4 s)
    # Re-read the motor states this often while driving, so a motor that switched itself off
    # is noticed within 0.1 s and the other one can be stopped before the robot lurches
    STATE_CHECK_INTERVAL = 0.1  # s
    # Turning on the spot: slower tracks mean a smaller back-voltage, so a sudden blockage
    # causes a smaller current jump (I = (U_applied - U_induced) / R)
    SPIN_MAX_WHEEL_SPEED = 0.5  # turns/s per track when (almost) not driving forward

    # ── ODrive hardware watchdog ──────────────────────────────────────────────
    # The ODrive keeps its last speed forever if nobody tells it otherwise. With its own watchdog
    # on, it switches the motors off by itself (axis error WATCHDOG_TIMER_EXPIRED, 0x800) when the
    # command loop below stops feeding it: Jetson reset or brown-out, USB drop, frozen driver.
    # Set in the ODrive's RAM only (never saved): other ODrive tools are not affected.
    ODRIVE_WATCHDOG_TIMEOUT = 0.5   # s
    AXIS_ERROR_WATCHDOG = 0x800

    def __init__(self):
        super().__init__('field_friend_odrive_driver')

        # ROS parameters (fall back to the class defaults above)
        for name in ('LEFT_AXIS', 'RIGHT_AXIS', 'LEFT_POLARITY', 'RIGHT_POLARITY',
                     'WHEEL_BASE', 'WHEEL_RADIUS', 'MAX_WHEEL_SPEED',
                     'MIN_WHEEL_SPEED', 'IDLE_TIMEOUT', 'CONTROL_RATE', 'MAX_ACCEL',
                     'SPIN_MAX_WHEEL_SPEED'):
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
        self._target         = (0.0, 0.0)         # wanted (left, right) turns/s, set by /cmd_vel
        self._current        = (0.0, 0.0)         # ramped value last sent to the ODrive
        self._axes_ready     = False              # both axes known to be in closed loop
        self._fault          = False              # a motor dropped out: both stopped until released
        self._link_hold      = False              # commands stopped arriving: stopped until released
        self._last_gap       = 0.0                # s, longest recent pause between drive commands
        self._last_state_check = 0.0

        # Odometry state (odom frame = where the driver was started)
        self._x = self._y = self._theta = 0.0
        self._prev_turns = None

        # Connect to ODrive
        self.odrv = None
        self._feed_failures = 0
        self._next_reconnect = 0.0
        self.get_logger().info("Connecting to ODrive...")
        try:
            self._connect(timeout=15)
            self.get_logger().info(
                f"ODrive connected.\n"
                f"  LEFT_AXIS={self.LEFT_AXIS}  RIGHT_AXIS={self.RIGHT_AXIS}\n"
                f"  LEFT_POLARITY={self.LEFT_POLARITY}  RIGHT_POLARITY={self.RIGHT_POLARITY}\n"
                f"  Wheel base={self.WHEEL_BASE}m  radius={self.WHEEL_RADIUS}m\n"
                f"  Idle timeout={self.IDLE_TIMEOUT}s  "
                f"ODrive watchdog={self.ODRIVE_WATCHDOG_TIMEOUT}s"
            )
        except Exception as e:
            self.get_logger().error(f"ODrive connection failed: {e} – will keep trying")

        # ROS subscriptions
        # Depth 1: only the newest command matters, older ones are dropped
        self.create_subscription(Twist, '/cmd_vel',        self._cmd_callback,    1)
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

        # Motor telemetry for the web app's plot: /odrive/telemetry (JSON string, 20 Hz)
        self._telemetry_pub = None
        self._gains = None
        if self.declare_parameter('telemetry', True).value:
            self._telemetry_pub = self.create_publisher(String, '/odrive/telemetry', 10)

        # Raw sensor readings for the web app's sensor page (noise / filter decisions):
        # /sensors/odrive (JSON string, 20 Hz). Kept apart from the controller telemetry above.
        self._sensors_pub = None
        if self.declare_parameter('sensors', True).value:
            self._sensors_pub = self.create_publisher(String, '/sensors/odrive', 10)

        # Speed controller gains, changeable while driving (for tuning with the motor plot):
        #   ros2 param set /field_friend_odrive_driver left_vel_gain 0.5
        # Applied to the ODrive's RAM only – a power cycle restores the saved gains.
        # -1 = leave the ODrive's current value.
        for side in ('left', 'right'):
            for gain in ('vel_gain', 'vel_integrator_gain'):
                self.declare_parameter(f'{side}_{gain}', -1.0)
        self.add_on_set_parameters_callback(self._on_gain_change)

        # Watchdog thread
        self._watchdog = threading.Thread(target=self._watchdog_loop, daemon=True)
        self._watchdog.start()

        # Command loop thread
        self._control = threading.Thread(target=self._control_loop, daemon=True)
        self._control.start()

    # =========================================================================
    # Callbacks
    # =========================================================================

    def _on_gain_change(self, params):
        """Write left/right speed controller gains to the ODrive when the parameters change."""
        from rcl_interfaces.msg import SetParametersResult
        for p in params:
            side, _, gain = p.name.partition('_')
            if side not in ('left', 'right') or gain not in ('vel_gain', 'vel_integrator_gain'):
                continue
            value = float(p.value)
            if value < 0:
                continue                         # -1: keep the ODrive's value
            if self.odrv is None:
                return SetParametersResult(successful=False, reason='ODrive not connected')
            try:
                with self._io_lock:
                    axis = self._get_axis(self.LEFT_AXIS if side == 'left' else self.RIGHT_AXIS)
                    setattr(axis.controller.config, gain, value)
                self.get_logger().info(f"{side} {gain} = {value} (not saved; a power cycle restores the saved value)")
            except Exception as e:
                return SetParametersResult(successful=False, reason=str(e))
        return SetParametersResult(successful=True)

    def _estop_callback(self, msg: Bool):
        was_active = self.e_stop_active
        self.e_stop_active = msg.data
        # Act on the transition only: the bridge repeats the state at 20 Hz, and sending
        # "idle" to the ODrive 20x per second floods its USB link.
        if self.e_stop_active and not was_active:
            self.get_logger().error("EMERGENCY STOP – motors idle")
            with self._lock:
                self._target = (0.0, 0.0)
            self._idle_axes()
        elif was_active and not self.e_stop_active:
            self.get_logger().info("E-stop released")

    def _cmd_callback(self, msg: Twist):
        if self.e_stop_active or self.odrv is None:
            return

        v = msg.linear.x    # m/s
        w = msg.angular.z   # rad/s

        # Explicit stop ('k' key in teleop sends all zeros); also the "controls released" signal
        if abs(v) < 0.001 and abs(w) < 0.001:
            with self._lock:
                self._target = (0.0, 0.0)
                was_held, self._link_hold = self._link_hold, False
                # Standing still is not a gap: the next drive command must not be measured
                # against the last one before this stop (pressing a key again 1 s later)
                self._last_cmd_time = 0.0
            if was_held:
                self.get_logger().info("Controls released after a connection gap – may drive again")
            return

        now = time.time()
        with self._lock:
            # A pause between drive commands means the link (WiFi, rosbridge) stalled. Commands
            # that were held up can then arrive late, all at once.
            gap = now - self._last_cmd_time
            if gap < 2.0:
                self._last_gap = max(self._last_gap * 0.9, gap)
                if gap > self.GAP_WARN:
                    self.get_logger().warn(f"Drive commands {gap:.2f} s apart (connection stalled)",
                                           throttle_duration_sec=1.0)
            self._last_cmd_time = now
            if self._link_hold:
                # After the watchdog stopped the robot, a late command must never start it
                # again: drive only after the controls were released (a zero command)
                self.get_logger().warn("Stopped after a connection gap: release the controls to drive again",
                                       throttle_duration_sec=2.0)
                return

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

        # Hard clamp to protect motors (lower when turning on the spot)
        limit = self.MAX_WHEEL_SPEED
        if abs(v) < 0.05:
            limit = min(limit, self.SPIN_MAX_WHEEL_SPEED)
        v_left_ts  = max(-limit, min(limit, v_left_ts))
        v_right_ts = max(-limit, min(limit, v_right_ts))

        # No USB here: the command loop sends it
        with self._lock:
            self._target = (v_left_ts, v_right_ts)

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
                if self._telemetry_pub is not None:
                    # Gains change only by hand (odrivetool), so once per second is enough
                    self._gains = {
                        name: {'vel_gain': round(float(a.controller.config.vel_gain), 3),
                               'vel_integrator_gain': round(float(a.controller.config.vel_integrator_gain), 3)}
                        for name, a in (('left', self._get_axis(self.LEFT_AXIS)),
                                        ('right', self._get_axis(self.RIGHT_AXIS)))}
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
                axes = ((left_axis, self.LEFT_POLARITY), (right_axis, self.RIGHT_POLARITY))
                if self._telemetry_pub is not None or self._sensors_pub is not None:
                    # Motor current actually flowing (A), signed in the track's forward direction
                    iq_meas = [float(a.motor.current_control.Iq_measured) * p for a, p in axes]
                if self._telemetry_pub is not None:
                    # Motor current wanted by the velocity controller (A)
                    iq_set = [float(a.motor.current_control.Iq_setpoint) * p for a, p in axes]
                if self._sensors_pub is not None:
                    vbus = float(self.odrv.vbus_voltage)
                    ibus = float(self.odrv.ibus)    # current drawn from the battery (A)
        except Exception as e:
            self.get_logger().warn(f"Odometry read error: {e}", throttle_duration_sec=5.0)
            return

        if self._telemetry_pub is not None:
            cmd_l, cmd_r = self._current
            self._telemetry_pub.publish(String(data=json.dumps({
                't': round(time.time(), 3),
                'left':  {'cmd': round(cmd_l, 3), 'vel': round(left_vel, 3),
                          'iq_set': round(iq_set[0], 2), 'iq': round(iq_meas[0], 2)},
                'right': {'cmd': round(cmd_r, 3), 'vel': round(right_vel, 3),
                          'iq_set': round(iq_set[1], 2), 'iq': round(iq_meas[1], 2)},
                'gains': self._gains,
                'hold': self._link_hold or self._fault,   # stopped until the controls are released
                'gap': round(self._last_gap, 2),          # s, recent longest pause between commands
            })))

        if self._sensors_pub is not None:
            # Unrounded on purpose: the sensor page judges the noise of these values
            self._sensors_pub.publish(String(data=json.dumps({
                't': time.time(),
                'vbus': vbus, 'ibus': ibus,
                'left':  {'iq': iq_meas[0], 'vel': left_vel,  'pos': left_turns},
                'right': {'iq': iq_meas[1], 'vel': right_vel, 'pos': right_turns},
            })))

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
                elapsed   = time.time() - self._last_cmd_time
                timed_out = elapsed >= self.IDLE_TIMEOUT
                if timed_out and self._target != (0.0, 0.0):
                    self._target = (0.0, 0.0)   # the command loop ramps down to a stop
                    self._link_hold = True      # and stays stopped until a zero command arrives
                    self.get_logger().warn(f"No drive command for {elapsed:.2f} s: stopped. "
                                           "Release the controls to drive again.")

    # =========================================================================
    # Command loop
    # =========================================================================

    def _control_loop(self):
        """Send the newest target to the ODrive at a fixed rate, ramped by MAX_ACCEL."""
        period = 1.0 / self.CONTROL_RATE
        max_step = self.MAX_ACCEL * period
        while self._running:
            time.sleep(period)
            if self.odrv is None:
                self._try_reconnect()
                continue
            # Feed the ODrive watchdog on every pass, standing still too: if this loop ever
            # stops running, the ODrive stops the motors on its own
            if not self._feed_odrive_watchdog():
                continue
            if self.e_stop_active:
                self._current = (0.0, 0.0)
                self._axes_ready = False
                continue
            with self._lock:
                target = self._target
            if self._fault:
                # Stay stopped until the driver releases the controls (target back to zero)
                if target == (0.0, 0.0):
                    self._fault = False
                    self.get_logger().info("Controls released – motors may be driven again")
                continue
            current = tuple(c + max(-max_step, min(max_step, t - c))
                            for c, t in zip(self._current, target))
            if current == self._current and current == (0.0, 0.0):
                continue                        # standing still: no USB traffic
            if not self._drive(*current):
                self._current = (0.0, 0.0)
                continue
            if current == (0.0, 0.0):
                self._reset_integrators()       # just came to a stop
            self._current = current

    # =========================================================================
    # Motor control helpers
    # =========================================================================

    # A USB drop (seen when the motors switch on) leaves the old connection object dead.
    # Without reconnecting, the rover stays stopped until the launch is restarted.
    FEED_FAILURES_LOST = 3        # failed feeds in a row (0.15 s) = connection lost
    RECONNECT_INTERVAL = 2.0      # s between attempts

    def _connect(self, timeout):
        odrv = odrive.find_any(timeout=timeout)
        # Firmware 0.5.1 has no clear_errors(); reset the error fields per axis.
        # This also clears the watchdog error (0x800) left by the drop.
        for ax in (odrv.axis0, odrv.axis1):
            ax.controller.input_vel = 0.0
            ax.error = 0
            ax.motor.error = 0
            ax.encoder.error = 0
            ax.controller.error = 0
        self.odrv = odrv
        self._feed_failures = 0
        self._enable_odrive_watchdog()

    def _connection_lost(self, error):
        self.get_logger().error(f"ODrive connection lost ({error}). Its watchdog stops the motors; "
                                "reconnecting...")
        self.odrv = None
        self._current = (0.0, 0.0)
        self._axes_ready = False
        self._prev_turns = None                 # odometry: no jump after reconnecting
        with self._lock:
            self._motors_running = False
        self._next_reconnect = time.time() + 0.5

    def _try_reconnect(self):
        if time.time() < self._next_reconnect:
            return
        self._next_reconnect = time.time() + self.RECONNECT_INTERVAL
        try:
            self._connect(timeout=1.5)
        except Exception as e:
            self.odrv = None
            self.get_logger().warn(f"ODrive not found yet ({type(e).__name__})",
                                   throttle_duration_sec=10.0)
            return
        # Never continue a held command after a drop: drive again only after the controls
        # were released (target zero)
        self._fault = True
        self.get_logger().warn("ODrive reconnected. Release the controls to drive again.")

    def _enable_odrive_watchdog(self):
        with self._io_lock:
            for ax in (self.odrv.axis0, self.odrv.axis1):
                ax.config.watchdog_timeout = self.ODRIVE_WATCHDOG_TIMEOUT
                ax.watchdog_feed()
                ax.config.enable_watchdog = True
        self.get_logger().info(f"ODrive watchdog on ({self.ODRIVE_WATCHDOG_TIMEOUT} s): "
                               "motors stop by themselves if this driver goes silent")

    def _disable_odrive_watchdog(self):
        try:
            with self._io_lock:
                for ax in (self.odrv.axis0, self.odrv.axis1):
                    ax.config.enable_watchdog = False
        except Exception as e:
            self.get_logger().warn(f"Could not switch the ODrive watchdog off: {e}")

    def _feed_odrive_watchdog(self) -> bool:
        try:
            with self._io_lock:
                self.odrv.axis0.watchdog_feed()
                self.odrv.axis1.watchdog_feed()
            self._feed_failures = 0
            return True
        except Exception as e:
            self._feed_failures += 1
            self.get_logger().warn(f"ODrive watchdog feed failed: {e}", throttle_duration_sec=2.0)
            if self._feed_failures >= self.FEED_FAILURES_LOST:
                self._connection_lost(e)
            return False

    def _get_axis(self, index: int):
        return self.odrv.axis0 if index == 0 else self.odrv.axis1

    def _drive(self, left_turns_s: float, right_turns_s: float) -> bool:
        """Apply velocities; (re-)enable closed loop only when needed.
        Returns False if nothing was sent (a motor dropped out, or a USB error)."""
        try:
            with self._io_lock:
                left_axis  = self._get_axis(self.LEFT_AXIS)
                right_axis = self._get_axis(self.RIGHT_AXIS)
                axes = (('left', left_axis), ('right', right_axis))

                # Reading the states costs USB time, so only check them now and then
                now = time.time()
                if not self._axes_ready or now - self._last_state_check > self.STATE_CHECK_INTERVAL:
                    self._last_state_check = now
                    off = [name for name, axis in axes if axis.current_state != 8]
                    if self._axes_ready and off:
                        # A motor switched itself off while driving: stop the other one too,
                        # otherwise it keeps pushing and the robot lurches
                        self._motor_fault(off, axes)
                        return False
                    for name, axis in axes:
                        if name in off:
                            self._enable_axis(name, axis)
                    self._axes_ready = not off

                left_axis.controller.input_vel  = left_turns_s  * self.LEFT_POLARITY
                right_axis.controller.input_vel = right_turns_s * self.RIGHT_POLARITY

            with self._lock:
                self._motors_running = (left_turns_s, right_turns_s) != (0.0, 0.0)
            return True

        except Exception as e:
            self._axes_ready = False
            self.get_logger().warn(f"Drive error: {e}", throttle_duration_sec=2.0)
            return False

    def _motor_fault(self, off, axes):
        """One motor dropped out of closed loop while driving: stop both, report why."""
        for name, axis in axes:
            axis.controller.input_vel = 0.0
            if name not in off:
                axis.requested_state = 1        # idle: no more force from the healthy side
        reasons = ', '.join(f"{name}: axis={hex(int(axis.error))} motor={hex(int(axis.motor.error))}"
                            for name, axis in axes if name in off)
        self.get_logger().error(f"{' and '.join(off)} motor switched off while driving ({reasons}) – "
                                "both motors stopped. Release the controls to drive again.")
        self._axes_ready = False
        # The target is left alone on purpose: the fault ends only when the driver lets go
        # (the app sends zero, or the 0.5 s watchdog zeroes it), not while a button is held
        self._fault = True
        with self._lock:
            self._motors_running = False

    def _reset_integrators(self):
        """Forget the force the speed controllers built up (e.g. while stuck), so no current
        keeps flowing at standstill and nothing is released with a jerk on the next command."""
        try:
            with self._io_lock:
                for axis in (self.odrv.axis0, self.odrv.axis1):
                    axis.controller.vel_integrator_torque = 0.0
        except Exception as e:
            self.get_logger().warn(f"Integrator reset failed: {e}", throttle_duration_sec=10.0)

    # Axis errors that are transient on the ODrive v3.6 and safe to clear automatically:
    # CURRENT_MEASUREMENT_TIMEOUT (0x08) and its consequence MOTOR_DISARMED (0x20).
    AUTO_CLEAR_AXIS_ERRORS = 0x08 | 0x20
    # A short current overshoot (a blocked track) switches a motor off with axis MOTOR_FAILED (0x40)
    # + motor CURRENT_LIMIT_VIOLATION (0x1000). Cleared automatically, but only on a new command
    # after the controls were released, and only once per OVERCURRENT_CLEAR_INTERVAL.
    OVERCURRENT_AXIS_ERROR  = 0x40
    OVERCURRENT_MOTOR_ERROR = 0x1000
    OVERCURRENT_CLEAR_INTERVAL = 10.0  # s

    def _enable_axis(self, name, axis):
        """Request closed loop; report (and for transient errors, clear) ODrive errors."""
        errors = (int(axis.error), int(axis.motor.error), int(axis.encoder.error), int(axis.controller.error))
        if any(errors):
            now = time.time()
            last = self._last_clear.get(name, 0.0)
            if errors[0] & self.AXIS_ERROR_WATCHDOG and now - last > 2.0:
                # The ODrive stopped itself because this driver went silent (restart, USB drop).
                # A new command means we are back: clear it and go on.
                self.get_logger().warn(f"{name} motor was stopped by the ODrive watchdog "
                                       "(driver was silent) → clearing")
                axis.error = int(axis.error) & ~self.AXIS_ERROR_WATCHDOG
                errors = (int(axis.error),) + errors[1:]
            transient = errors[0] & ~self.AUTO_CLEAR_AXIS_ERRORS == 0 and not any(errors[1:])
            overcurrent = (errors[0] & ~(self.AUTO_CLEAR_AXIS_ERRORS | self.OVERCURRENT_AXIS_ERROR) == 0
                           and errors[1] == self.OVERCURRENT_MOTOR_ERROR and not any(errors[2:]))
            text = (f"{name} motor refuses closed loop – ODrive errors: axis={hex(errors[0])} "
                    f"motor={hex(errors[1])} encoder={hex(errors[2])} controller={hex(errors[3])}")
            if transient and now - last > 2.0:
                self.get_logger().warn(text + " → transient, clearing and retrying")
                axis.error = 0
                self._last_clear[name] = now
            elif overcurrent and now - self._last_clear.get(name + '_oc', 0.0) > self.OVERCURRENT_CLEAR_INTERVAL:
                self.get_logger().warn(text + " → current overshoot (blocked track), clearing and retrying")
                axis.motor.error = 0
                axis.error = 0
                self._last_clear[name + '_oc'] = now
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
            self._axes_ready = False
            with self._lock:
                self._motors_running = False
        except Exception as e:
            self.get_logger().warn(f"Idle error: {e}")

    def destroy_node(self):
        self._running = False
        self.get_logger().info("Shutting down...")
        self._stop_motors()
        self._idle_axes()
        if self.odrv is not None:
            self._disable_odrive_watchdog()     # idle now; let other ODrive tools work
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
