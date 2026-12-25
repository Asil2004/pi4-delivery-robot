#!/bin/bash
set -e

source /opt/ros/humble/setup.bash
if [ -f /opt/ldlidar_ws/install/setup.bash ]; then
    source /opt/ldlidar_ws/install/setup.bash
fi
if [ -f /ros2_ws/install/setup.bash ]; then
    source /ros2_ws/install/setup.bash
fi

exec "$@"
