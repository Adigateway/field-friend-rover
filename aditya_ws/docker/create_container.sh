#!/bin/bash
# Creates the robot container "aditya_ff" on the Jetson Nano (run once, after building the image).
# --privileged + /dev mount: access to ODrive, GNSS, camera and the Robot Brain UART (/dev/ttyTHS1)
# --network host: ROS 2 / rosbridge reachable from the laptop and the app
set -e
docker run -it --name aditya_ff \
    --privileged --network host --runtime nvidia \
    -v /dev:/dev \
    -v "$HOME/aditya_ws:/root/aditya_ws" \
    fieldfriend:humble bash
