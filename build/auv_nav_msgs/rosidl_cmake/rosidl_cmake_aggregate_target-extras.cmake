# generated from rosidl_cmake/cmake/rosidl_cmake_aggregate_target-extras.cmake.in

# Create a convenience aggregate target auv_nav_msgs::auv_nav_msgs
# that links all generated interface targets, so downstream packages can use
# a single modern CMake target name instead of ${auv_nav_msgs_TARGETS}.
if(auv_nav_msgs_TARGETS AND NOT TARGET auv_nav_msgs::auv_nav_msgs)
  add_library(auv_nav_msgs::auv_nav_msgs INTERFACE IMPORTED)
  set_target_properties(auv_nav_msgs::auv_nav_msgs PROPERTIES
    INTERFACE_LINK_LIBRARIES "${auv_nav_msgs_TARGETS}")
endif()
