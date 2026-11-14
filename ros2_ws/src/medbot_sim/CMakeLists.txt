cmake_minimum_required(VERSION 3.8)
project(medbot_sim)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Pure sensor-model math, importable so it can be unit-tested without a ROS graph.
ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY worlds launch config models
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/x3_scan_noise_node.py
  scripts/gt_pose_node.py
  scripts/person_spawner_node.py
  scripts/scan_static_node.py
  scripts/depth_noise_node.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(medbot_sim_unit test)
endif()

ament_package()
