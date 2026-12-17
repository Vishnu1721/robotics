cmake_minimum_required(VERSION 3.10)
project(rbl_interop CXX)
set(CMAKE_CXX_STANDARD 17)

find_package(unitree_sdk2 REQUIRED)

# State-only publisher used to verify unitree_sdk2 (CycloneDDS 0.10.2) <-> ROS 2 (Jazzy/Humble) interop.
add_executable(rbl_lowstate_probe lowstate_probe.cpp)
target_link_libraries(rbl_lowstate_probe unitree_sdk2)
