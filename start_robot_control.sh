#!/bin/bash

echo "=============================="
echo " Starting Robot Control Stack "
echo " (inside container)           "
echo "=============================="

# -------- CONFIG --------
PS3_EVENT="/dev/input/event7"

# -------- STEP 1: Start xboxdrv --------
echo "[1/3] Starting PS3 controller (xboxdrv)..."

xboxdrv --evdev $PS3_EVENT --detach-kernel-driver &
XBOXDRV_PID=$!

sleep 2

# -------- STEP 2: Source ROS --------
echo "[2/3] Sourcing ROS 2 Humble..."
source /opt/ros/humble/setup.bash

# -------- STEP 3: Start joy_node --------
echo "[3/3] Starting joy_node..."
ros2 run joy joy_node &
JOY_PID=$!

sleep 2

echo "Starting teleop_twist_joy..."
ros2 run teleop_twist_joy teleop_node &
TELEOP_PID=$!

echo "=============================="
echo " Robot Control READY ✅"
echo "=============================="
echo " Deadman button REQUIRED to move"
echo " Press Ctrl+C to stop everything"

# -------- WAIT --------
wait $XBOXDRV_PID $JOY_PID $TELEOP_PID
