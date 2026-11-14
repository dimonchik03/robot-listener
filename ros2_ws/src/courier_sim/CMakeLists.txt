cmake_minimum_required(VERSION 3.8)
project(courier_sim)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Pure noise-model math, importable for unit tests without a ROS graph.
ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/mock_doa_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(courier_sim_unit test)
endif()

ament_package()
