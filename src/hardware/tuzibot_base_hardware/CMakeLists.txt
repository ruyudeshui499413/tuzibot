cmake_minimum_required(VERSION 3.8)
project(tuzibot_base_hardware)

find_package(ament_cmake REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(Threads REQUIRED)

add_library(zlac8015d_driver STATIC src/socket_can.cpp src/zlac8015d.cpp)
target_include_directories(zlac8015d_driver PUBLIC src)
target_compile_features(zlac8015d_driver PUBLIC cxx_std_17)
target_compile_options(zlac8015d_driver PRIVATE -Wall -Wextra -Wpedantic)
set_target_properties(zlac8015d_driver PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(zlac8015d_driver PUBLIC Threads::Threads)

add_library(tuzibot_base_system SHARED src/base_system.cpp)
target_compile_options(tuzibot_base_system PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(tuzibot_base_system
  diagnostic_msgs hardware_interface pluginlib rclcpp rclcpp_lifecycle std_msgs std_srvs)
target_link_libraries(tuzibot_base_system zlac8015d_driver)
pluginlib_export_plugin_description_file(hardware_interface hardware_plugins.xml)

add_executable(check_drive src/check_drive.cpp)
target_compile_options(check_drive PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(check_drive zlac8015d_driver)

install(TARGETS tuzibot_base_system LIBRARY DESTINATION lib)
install(TARGETS check_drive RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config urdf DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_zlac8015d test/test_zlac8015d.cpp)
  target_link_libraries(test_zlac8015d zlac8015d_driver)
endif()

ament_package()
