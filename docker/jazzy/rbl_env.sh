# Sourced by interactive shells in the rbl-jazzy container.
# shellcheck shell=bash
source /opt/ros/jazzy/setup.bash
if [ -f /opt/rbl/colcon/install/setup.bash ]; then
  source /opt/rbl/colcon/install/setup.bash
fi
export CMAKE_PREFIX_PATH="/opt/rbl/unitree_sdk2${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"

if [ "${ROS_DOMAIN_ID:-0}" = "0" ] || [ "${ROBOT_MODE:-sim}" != "sim" ]; then
  echo "!! rbl-jazzy: ROS_DOMAIN_ID must be non-zero and ROBOT_MODE=sim (simulation-only)." >&2
fi
