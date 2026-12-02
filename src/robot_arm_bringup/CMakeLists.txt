cmake_minimum_required(VERSION 3.8)
project(robot_arm_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config worlds
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(reference_arm_launch test/test_reference_arm_launch.py TIMEOUT 60)
  ament_add_pytest_test(phase3_motion test/test_phase3_motion.py TIMEOUT 180)
  ament_add_pytest_test(sim_joystick test/test_sim_joystick.py TIMEOUT 100)
  ament_add_pytest_test(stm32_joystick_bridge test/test_stm32_joystick_bridge.py TIMEOUT 100)
  ament_add_pytest_test(joystick_pairs test/test_joystick_pairs.py TIMEOUT 95)
endif()

ament_package()
