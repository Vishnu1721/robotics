# RB Labs hackathon: Ubuntu 24.04 + ROS 2 Jazzy dev image (arm64), simulation-only.
# Build context: docker/ (shared files live in docker/common/).
# Base pinned by digest (ros:jazzy-ros-base, linux/arm64, pulled 2026-12-14).
FROM ros:jazzy-ros-base@sha256:c7f97b40c5f31c00622bad14535a1fda6cc4d650f3c4c1b21e898cb68e68f75c

ARG DEBIAN_FRONTEND=noninteractive

# ROS: Cyclone DDS RMW (+ IDL generator required by unitree_ros2), example interfaces/demos
#      used only by the self-test.
# Unitree C++ SDK deps: per its README, minus libboost-all-dev. Only Boost.ProgramOptions
#      is actually used (g1/h2 examples), which saves several hundred MB.
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-rmw-cyclonedds-cpp \
        ros-jazzy-rosidl-generator-dds-idl \
        ros-jazzy-example-interfaces \
        ros-jazzy-demo-nodes-cpp \
        libyaml-cpp-dev libeigen3-dev libboost-program-options-dev libfmt-dev \
        iproute2 \
    && rm -rf /var/lib/apt/lists/*

COPY common/cyclonedds_lo.xml /etc/rbl/cyclonedds_lo.xml
COPY common/rbl_env.sh /etc/rbl/rbl_env.sh

# Simulation-only defaults (also enforced by compose: network_mode none).
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    ROS_DOMAIN_ID=1 \
    ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
    CYCLONEDDS_URI=file:///etc/rbl/cyclonedds_lo.xml \
    RBL_PREFIX=/opt/rbl \
    ROBOT_MODE=sim

RUN echo 'source /etc/rbl/rbl_env.sh' >> /root/.bashrc

WORKDIR /ws
CMD ["sleep", "infinity"]
