cmake_minimum_required(VERSION 3.8)
project(tuzibot_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch rviz urdf
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
)
install(PROGRAMS scripts/feeder_hose_preview.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
