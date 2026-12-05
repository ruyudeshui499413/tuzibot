cmake_minimum_required(VERSION 3.8)
project(tuzibot_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
)
install(PROGRAMS scripts/arm_on_ble.py DESTINATION lib/${PROJECT_NAME})

ament_package()
