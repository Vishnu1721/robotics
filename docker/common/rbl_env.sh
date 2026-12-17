# Sourced by interactive shells in the rbl-<distro> containers (rbl-jazzy, rbl-humble).
# shellcheck shell=bash
# ROS_DISTRO is set by the official ros:<distro> base images.
source "/opt/ros/${ROS_DISTRO:?ROS_DISTRO not set}/setup.bash"
if [ -f /opt/rbl/colcon/install/setup.bash ]; then
  source /opt/rbl/colcon/install/setup.bash
fi
export CMAKE_PREFIX_PATH="/opt/rbl/unitree_sdk2${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"

if [ "${ROS_DISTRO_DOMAIN_CHECK:-1}" = "1" ] && { [ "${ROS_DOMAIN_ID:-0}" = "0" ] || [ "${ROBOT_MODE:-sim}" != "sim" ]; }; then
  echo "!! rbl-${ROS_DISTRO}: ROS_DOMAIN_ID must be non-zero and ROBOT_MODE=sim (simulation-only)." >&2
fi
