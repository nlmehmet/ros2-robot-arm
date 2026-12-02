cmake_minimum_required(VERSION 3.8)
project(robot_arm_control)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)

find_package(controller_interface REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(joint_trajectory_controller REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(trajectory_msgs REQUIRED)

add_library(guarded_trajectory_controller SHARED src/guarded_trajectory_controller.cpp)
ament_target_dependencies(guarded_trajectory_controller
  controller_interface joint_trajectory_controller pluginlib rclcpp rclcpp_action trajectory_msgs
)
pluginlib_export_plugin_description_file(controller_interface controller_plugins.xml)
install(TARGETS guarded_trajectory_controller LIBRARY DESTINATION lib)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

add_library(stm32_mock STATIC src/stm32_mock.cpp)
target_include_directories(stm32_mock PUBLIC include)

add_library(stm32_joystick_protocol STATIC src/joystick_protocol.cpp)
target_include_directories(stm32_joystick_protocol PUBLIC include)

add_library(linux_serial_port STATIC src/linux_serial_port.cpp)

add_library(stm32_linux_serial STATIC src/linux_serial_transport.cpp)
target_link_libraries(stm32_linux_serial PUBLIC stm32_mock PRIVATE linux_serial_port)

add_executable(stm32_joystick_bridge src/stm32_joystick_bridge.cpp)
target_link_libraries(stm32_joystick_bridge stm32_joystick_protocol linux_serial_port)
ament_target_dependencies(stm32_joystick_bridge diagnostic_msgs rcl_interfaces rclcpp sensor_msgs std_srvs)
install(TARGETS stm32_joystick_bridge DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_joystick_protocol test/test_joystick_protocol.cpp)
  target_link_libraries(test_joystick_protocol PRIVATE stm32_joystick_protocol)
  add_test(NAME stm32_joystick_protocol COMMAND test_joystick_protocol)
  add_executable(test_stm32_mock test/test_stm32_mock.cpp)
  target_link_libraries(test_stm32_mock PRIVATE stm32_mock)
  add_test(NAME stm32_mock COMMAND test_stm32_mock)
  add_executable(test_linux_serial_transport test/test_linux_serial_transport.cpp)
  target_link_libraries(test_linux_serial_transport PRIVATE stm32_linux_serial "-Wl,--wrap=write")
  add_test(NAME stm32_linux_serial COMMAND test_linux_serial_transport)
  set_tests_properties(stm32_linux_serial PROPERTIES TIMEOUT 10)
endif()

ament_package()
