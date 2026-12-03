# ROS 2 Rolling + Gazebo Sim Dockerfile for Rovo Simulation
# 
# Uses ROVO-base-image as the base which contains:
# - ROS 2 Rolling desktop
# - Navigation2 stack
# - All overlay packages (sensor drivers, Nav2 tools)
#
# All ROS packages are in the host's ros2_ws/src folder and mounted into the container.
# No packages are built in the Dockerfile - they are built on the host or in the container
# via the mounted workspace.
#
# Build:    docker build -t rovosim:latest .
# Run:      docker run -it --rm --gpus all -p 8080:8080 rovosim:latest
#
# For better GPU performance:
#   docker run -it --rm --gpus all --ipc=host --ulimit memlock=-1 --ulimit stack=-1 rovosim:latest

# Configuration - change these to customize the build
ARG ROS2_DISTRO=rolling
ARG GZ_VERSION=rolling

# =============================================================================
# Single stage: Base image with ROS 2 and Gazebo Sim + development tools
# =============================================================================
FROM rovo-base-image:latest

# Set environment variables
ENV DEBIAN_FRONTEND=noninteractive

# Install Gazebo Sim specific dependencies
RUN apt-get update && \
    apt-get install -y --no-install-recommends \
    python3-colcon-common-extensions \
    python3-pip \
    git \
    wget \
    curl \
    gnupg \
    build-essential \
    cmake \
    vim \
    nano \
    tmux \
    htop \
    net-tools \
    iproute2 \
    libgl1-mesa-dev \
    libglu1-mesa-dev \
    libxcb-cursor0 \
    ros-rolling-rmw-zenoh-cpp \
    ros-rolling-gz-ros2-control \
    ros-rolling-ros-gz \
    ros-rolling-xacro \
    ros-rolling-joint-state-publisher-gui \
    ros-rolling-ros-gz-sim \
    ros-rolling-ros-gz-bridge \
    ros-rolling-gz-utils-vendor \
    ros-rolling-gz-math-vendor \
    ros-rolling-joy \
    ros-rolling-teleop-twist-joy \
    ros-rolling-teleop-twist-keyboard \
    ros-rolling-rmw-cyclonedds-cpp

# VirtualGL EGL backend renders into the Orin GPU from inside the container;
# its X11 transport forwards rendered frames through the SSH-forwarded display.
RUN curl -fsSL https://packagecloud.io/dcommander/virtualgl/gpgkey | \
      gpg --dearmor -o /usr/share/keyrings/virtualgl.gpg && \
    echo "deb [signed-by=/usr/share/keyrings/virtualgl.gpg] https://packagecloud.io/dcommander/virtualgl/any any main" \
      > /etc/apt/sources.list.d/virtualgl.list && \
    apt-get update && \
    apt-get install -y --no-install-recommends virtualgl && \
    rm -rf /var/lib/apt/lists/*

# Install Python dependencies
RUN pip3 install --no-cache-dir --break-system-packages numpy orjson

RUN mkdir -p /opt/sim/ros2_ws/src /opt/sim/ros2_ws/build /opt/sim/ros2_ws/install /opt/sim/ros2_ws/log

RUN apt update && apt upgrade -y --fix-broken

# Setup automatic environment sourcing in root user's .bashrc
# The base image already sources ROS 2, so we just need to source the sim workspace
RUN echo source /opt/ros/rolling/setup.bash >> /root/.bashrc && \
    echo source /opt/nav2_ws/install/setup.bash >> /root/.bashrc && \
    echo source /opt/overlay_ws/install/setup.bash >> /root/.bashrc && \
    echo source /opt/sim/ros2_ws/install/setup.bash >> /root/.bashrc

WORKDIR /opt/sim/ros2_ws
CMD ["bash"]
