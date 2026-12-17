# Injected via -DCMAKE_PROJECT_INCLUDE when building unitree_sdk2 (vendor sources stay untouched).
# Ubuntu 22.04 (ROS 2 Humble) ships yaml-cpp 0.7.0, which exports the target `yaml-cpp`.
# Newer unitree_sdk2 examples (example/h2x) link `yaml-cpp::yaml-cpp`, which only exists in
# yaml-cpp >= 0.8 (Ubuntu 24.04). Provide the namespaced alias when it is missing.
find_package(yaml-cpp QUIET)
if(TARGET yaml-cpp AND NOT TARGET yaml-cpp::yaml-cpp)
  get_target_property(_rbl_yaml_imported yaml-cpp IMPORTED)
  if(_rbl_yaml_imported)
    set_target_properties(yaml-cpp PROPERTIES IMPORTED_GLOBAL TRUE)
  endif()
  add_library(yaml-cpp::yaml-cpp ALIAS yaml-cpp)
  message(STATUS "rbl: added alias yaml-cpp::yaml-cpp -> yaml-cpp (yaml-cpp ${yaml-cpp_VERSION})")
endif()
