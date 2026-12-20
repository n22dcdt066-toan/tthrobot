cmake_minimum_required(VERSION 3.8...3.25)
project(tthrobot_navigation)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch config maps
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
