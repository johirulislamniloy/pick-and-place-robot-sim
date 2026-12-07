cmake_minimum_required(VERSION 3.8)
project(rus2_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf launch rviz worlds config
  DESTINATION share/${PROJECT_NAME}/)

ament_package()
