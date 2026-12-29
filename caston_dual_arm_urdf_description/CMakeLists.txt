cmake_minimum_required(VERSION 3.16)
project(caston_dual_arm_urdf_description)

find_package(ament_cmake REQUIRED)
install(DIRECTORY urdf meshes DESTINATION share/${PROJECT_NAME}
  PATTERN "*.original" EXCLUDE)
ament_package()
