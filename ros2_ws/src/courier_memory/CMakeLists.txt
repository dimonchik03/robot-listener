cmake_minimum_required(VERSION 3.8)
project(courier_memory)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# The pure logic (uk_text, matcher, store) installs as an importable package so
# it can be unit-tested with no ROS graph running; scripts/ holds the thin node.
ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS scripts/location_memory_node.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(courier_memory_unit test)
endif()

ament_package()
