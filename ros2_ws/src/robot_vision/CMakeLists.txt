cmake_minimum_required(VERSION 3.8)
project(robot_vision)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Detector, projection and object-memory maths are ROS-free, so the same code
# runs in the node, in the offline evaluation and in the unit tests.
ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/prepare_vision_assets.py
  scripts/object_perception_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(robot_vision_unit test)
endif()

ament_package()
