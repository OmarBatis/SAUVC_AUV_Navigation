cmake_minimum_required(VERSION 3.10)
project(auv_gz_plugins)

# Custom Gazebo Harmonic (gz-sim 8) systems for the SAUVC task simulation.
# Requires the Harmonic development packages, e.g. on Ubuntu 22.04 with the
# OSRF repository: sudo apt install libgz-sim8-dev
find_package(ament_cmake REQUIRED)
find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
find_package(gz-transport13 REQUIRED)
find_package(gz-msgs10 REQUIRED)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

set(SAUVC_PLUGINS SauvcHydrodynamicBody SauvcCagingGripper SauvcWorldMonitor SauvcJointStateRate)
add_library(SauvcHydrodynamicBody SHARED src/HydrodynamicBody.cc)
add_library(SauvcCagingGripper SHARED src/CagingGripper.cc)
add_library(SauvcWorldMonitor SHARED src/WorldMonitor.cc)
add_library(SauvcJointStateRate SHARED src/JointStateRate.cc)
foreach(plugin ${SAUVC_PLUGINS})
  target_link_libraries(${plugin} PRIVATE gz-sim8::gz-sim8 gz-plugin2::register gz-transport13::gz-transport13 gz-msgs10::gz-msgs10)
endforeach()

install(TARGETS ${SAUVC_PLUGINS}
  LIBRARY DESTINATION lib/${PROJECT_NAME}
  ARCHIVE DESTINATION lib/${PROJECT_NAME}
  RUNTIME DESTINATION lib/${PROJECT_NAME})

# Sourcing install/setup.bash adds the plugin directory to Gazebo's search path.
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/${PROJECT_NAME}.dsv.in")
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/${PROJECT_NAME}.sh.in")
ament_package()
