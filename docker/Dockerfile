FROM ros:humble-ros-base

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=humble

# Core tools + ROS 2 Humble SLAM / ICP Odometry / Map Server / Foxglove / CycloneDDS
RUN apt-get update && apt-get install -y --no-install-recommends \
    git \
    build-essential \
    cmake \
    python3-colcon-common-extensions \
    libudev-dev \
    usbutils \
    iproute2 \
    ffmpeg \
    v4l-utils \
    python3-aiohttp \
    python3-opencv \
    python3-serial \
    ros-humble-slam-toolbox \
    ros-humble-rtabmap-odom \
    ros-humble-nav2-map-server \
    ros-humble-foxglove-bridge \
    ros-humble-rmw-cyclonedds-cpp \
    ros-humble-tf2-tools \
    && rm -rf /var/lib/apt/lists/*

# Build official LDRobot LD19 ROS 2 driver
WORKDIR /opt/ldlidar_ws/src
RUN git clone --depth 1 https://github.com/ldrobotSensorTeam/ldlidar_stl_ros2.git

WORKDIR /opt/ldlidar_ws
RUN /bin/bash -c "source /opt/ros/humble/setup.bash && \
    colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release"

# Build custom LD19 2D SLAM bringup workspace
WORKDIR /ros2_ws/src
COPY ros2_ws/src/ld19_slam_bringup /ros2_ws/src/ld19_slam_bringup

WORKDIR /ros2_ws
RUN /bin/bash -c "source /opt/ros/humble/setup.bash && \
    source /opt/ldlidar_ws/install/setup.bash && \
    colcon build --symlink-install"

COPY amr_sim/index.html /amr_sim/index.html
COPY docker/entrypoint.sh /entrypoint.sh
RUN sed -i 's/\r$//' /entrypoint.sh && chmod +x /entrypoint.sh

RUN mkdir -p /maps

ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "ld19_slam_bringup", "slam_2d.launch.py"]
