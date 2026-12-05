cmake_minimum_required(VERSION 3.16)
project(nmpc_driving_gazebo)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch models worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/cmd_adapter.py scripts/scenario_node.py scripts/step_steer.py
  scripts/lane_node.py scripts/record_node.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  # own ROS domain: colcon may run the nmpc_driving launch test at the same time
  add_launch_test(test/test_sim_launch.py TIMEOUT 360 ENV ROS_DOMAIN_ID=42)
  add_launch_test(test/test_learned_mask.py TIMEOUT 120 ENV ROS_DOMAIN_ID=43)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_speed_profile test/test_speed_profile.py)
  ament_add_pytest_test(test_step_steer test/test_step_steer.py)
  ament_add_pytest_test(test_lane_fit test/test_lane_fit.py)
endif()

ament_package()
