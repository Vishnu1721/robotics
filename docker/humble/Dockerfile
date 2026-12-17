# RB Labs hackathon: Ubuntu 22.04 + ROS 2 Humble dev image (arm64), simulation-only.
# Humble is the distro Unitree documents for unitree_ros2 ("humble (recommend)"), and the one
# AgiBot A3 / LimX humanoid ROS 2 tooling targets.
# Build context: docker/ (shared files live in docker/common/).
# Base pinned by digest (ros:humble-ros-base, linux/arm64 v8, pulled 2026-12-17).
FROM ros:humble-ros-base@sha256:491afb71bdb1c8c024b06e3b70acda5fa6d33a012c17a70c642cd3703b58e4dc

ARG DEBIAN_FRONTEND=noninteractive

# Same minimal set as the Jazzy image:
#  - Cyclone DDS RMW + DDS IDL generator (needed by unitree_ros2 message packages)
#  - example interfaces + C++ demo nodes (self-test only)
#  - Unitree C++ SDK deps (README lists libboost-all-dev; only Boost.ProgramOptions is used)
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-humble-rmw-cyclonedds-cpp \
        ros-humble-rosidl-generator-dds-idl \
        ros-humble-example-interfaces \
        ros-humble-demo-nodes-cpp \
        libyaml-cpp-dev libeigen3-dev libboost-program-options-dev libfmt-dev \
        iproute2 \
    && rm -rf /var/lib/apt/lists/*

COPY common/cyclonedds_lo.xml /etc/rbl/cyclonedds_lo.xml
COPY common/rbl_env.sh /etc/rbl/rbl_env.sh

# Simulation-only defaults (also enforced by compose: network_mode none).
# Humble has no ROS_AUTOMATIC_DISCOVERY_RANGE (added in Iron); isolation comes from
# network_mode none + the loopback-only Cyclone config.
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    ROS_DOMAIN_ID=1 \
    CYCLONEDDS_URI=file:///etc/rbl/cyclonedds_lo.xml \
    RBL_PREFIX=/opt/rbl \
    ROBOT_MODE=sim

RUN echo 'source /etc/rbl/rbl_env.sh' >> /root/.bashrc

WORKDIR /ws
CMD ["sleep", "infinity"]
