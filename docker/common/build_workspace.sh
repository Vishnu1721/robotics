#!/usr/bin/env bash
# Runs INSIDE rbl-jazzy or rbl-humble (uses $ROS_DISTRO from the base image). Builds into the persistent /opt/rbl volume; /ws (the repo) is read-only.
#   1. unitree_sdk2 (C++) + its examples (compile only, never run) → /opt/rbl/unitree_sdk2
#   2. rbl interop test program (state-only publisher, domain 1) → /opt/rbl/interop
#   3. unitree_ros2 message packages (unitree_go, unitree_hg, unitree_api) + example pkg → /opt/rbl/colcon
set -eo pipefail
PREFIX=/opt/rbl
JOBS=${JOBS:-$(nproc)}
STEP=${1:-all}

build_sdk2() {
  echo "=== [1/3] unitree_sdk2 (C++), without ROS sourced to avoid mixing CycloneDDS versions"
  env -i HOME=/root PATH=/usr/sbin:/usr/bin:/sbin:/bin bash -ec "
    cmake -S /ws/sdk/unitree_sdk2 -B $PREFIX/build/unitree_sdk2 -DCMAKE_BUILD_TYPE=Release \
          -DBUILD_EXAMPLES=ON -DCMAKE_INSTALL_PREFIX=$PREFIX/unitree_sdk2 \
          -DCMAKE_PROJECT_INCLUDE=/ws/docker/common/yaml_cpp_compat.cmake
    cmake --build $PREFIX/build/unitree_sdk2 -j $JOBS
    cmake --install $PREFIX/build/unitree_sdk2"
}

build_interop() {
  echo "=== [2/3] rbl interop test program"
  env -i HOME=/root PATH=/usr/sbin:/usr/bin:/sbin:/bin bash -ec "
    cmake -S /ws/docker/common/interop -B $PREFIX/build/interop -DCMAKE_BUILD_TYPE=Release \
          -DCMAKE_PREFIX_PATH=$PREFIX/unitree_sdk2
    cmake --build $PREFIX/build/interop -j $JOBS"
}

build_ros2() {
  echo "=== [3/3] unitree_ros2 packages (colcon, ROS 2 ${ROS_DISTRO})"
  # shellcheck disable=SC1091
  source "/opt/ros/${ROS_DISTRO:?}/setup.bash"
  colcon --log-base $PREFIX/colcon/log build \
    --base-paths /ws/sdk/unitree_ros2/cyclonedds_ws/src/unitree /ws/sdk/unitree_ros2/example/src \
    --build-base $PREFIX/colcon/build --install-base $PREFIX/colcon/install \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    --event-handlers console_cohesion- summary+ \
    --parallel-workers 2
}

case "$STEP" in
  sdk2) build_sdk2 ;;
  interop) build_interop ;;
  ros2) build_ros2 ;;
  all) build_sdk2; build_interop; build_ros2 ;;
  *) echo "usage: $0 [all|sdk2|interop|ros2]"; exit 2 ;;
esac
echo "=== build '$STEP' done"
