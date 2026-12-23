#!/usr/bin/env bash
# Build and test on the Jetson. Use --no-deepstream to leave out the camera node.
set -eo pipefail
cd "$(dirname "$(readlink -f "$0")")/.."
[ -d /opt/ros/humble ] || { echo "ROS 2 Humble was not found. Build on the Jetson."; exit 1; }
camera=ON
[ "${1:-}" = "--no-deepstream" ] && camera=OFF
source /opt/ros/humble/setup.bash
# Two packages at a time, to stay within the Orin NX's memory.
colcon build --symlink-install --parallel-workers 2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_DEEPSTREAM_NODE=$camera
colcon test --return-code-on-test-failure --event-handlers console_direct+
