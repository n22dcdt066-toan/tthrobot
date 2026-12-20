cmake_minimum_required(VERSION 3.8...3.25)
project(tthrobot_bringup)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch fire_rknn
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/stm32_serial_bridge.py
    scripts/patrol_manager.py
    scripts/fire_detector.py
    scripts/teleop_wasd.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
