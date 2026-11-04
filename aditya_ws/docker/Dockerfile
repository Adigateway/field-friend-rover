# Field Friend robot stack — ROS 2 Humble for the Jetson Nano inside the Robot Brain.
#
# Build (on the Nano):   docker build -t fieldfriend:humble ~/aditya_ws/docker
# Create container:      ~/aditya_ws/docker/create_container.sh
#
# Uses the official arm64 ros:humble image (Ubuntu 22.04). The Nano's host is Ubuntu 18.04 /
# Docker 20.10.7; the container must run --privileged (see create_container.sh), which also
# disables the seccomp profile that would otherwise break Ubuntu 22.04 threads (clone3) on
# Docker < 20.10.10.
FROM ros:humble-ros-base

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-humble-rosbridge-suite \
        ros-humble-cv-bridge \
        ros-humble-teleop-twist-keyboard \
        python3-opencv \
        python3-serial \
        python3-pip \
        usbutils \
        wireless-tools \
        iproute2 \
    && rm -rf /var/lib/apt/lists/*

# Same ODrive Python library version that worked with the ODrive's firmware 0.5.1 on the Xavier
RUN pip3 install --no-cache-dir odrive==0.6.10.post0

RUN echo 'source /opt/ros/humble/setup.bash' >> /root/.bashrc \
 && echo '[ -f /root/aditya_ws/install/setup.bash ] && source /root/aditya_ws/install/setup.bash' >> /root/.bashrc

WORKDIR /root/aditya_ws
