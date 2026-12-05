cmake_minimum_required(VERSION 3.8)
project(tuzibot_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch rviz urdf
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
)
install(PROGRAMS scripts/bucket_elevator_demo.py scripts/stock_feeder_hose.py
  DESTINATION lib/${PROJECT_NAME}
)

set(workspace_tests "${CMAKE_CURRENT_SOURCE_DIR}/../../tests")
if(IS_DIRECTORY "${workspace_tests}")
  install(PROGRAMS
    "${workspace_tests}/check_feeder_access.py"
    "${workspace_tests}/check_modular_fit.py"
    DESTINATION lib/${PROJECT_NAME}
  )
endif()

ament_package()
