cmake_minimum_required(VERSION 3.8)
project(sanehal_sim)
find_package(ament_cmake REQUIRED)
install(DIRECTORY launch config urdf worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/voxel_map.py
  scripts/cloud_adapter.py
  scripts/check_sim.py
  scripts/keyboard_teleop.py
  DESTINATION lib/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(check_sim test/test_check_sim.py)
  ament_add_pytest_test(cloud_adapter test/test_cloud_adapter.py)
  ament_add_pytest_test(voxel_map test/test_voxel_map.py)
  ament_add_pytest_test(keyboard_teleop test/test_keyboard_teleop.py)
endif()
ament_package()
