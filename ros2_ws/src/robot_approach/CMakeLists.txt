cmake_minimum_required(VERSION 3.8)
project(robot_approach)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/doa_utterance_estimator.py
  scripts/acoustic_grounder.py
  scripts/approach_manager.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(robot_approach_unit test)
endif()

ament_package()
