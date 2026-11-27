cmake_minimum_required(VERSION 3.10)
project(xyz_octagon_1_line_assembly)
find_package(ament_cmake REQUIRED)
# CAD export (urdf + meshes), merged simulation body (meshes/sim), CAD-derived geometry (config).
install(DIRECTORY urdf meshes launch rviz config DESTINATION share/${PROJECT_NAME})
ament_package()
