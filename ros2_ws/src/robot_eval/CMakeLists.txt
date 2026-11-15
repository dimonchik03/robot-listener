cmake_minimum_required(VERSION 3.8)
project(robot_eval)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Pure scoring, planning and replay code: importable without a ROS graph, so the
# same functions score runs in the container and on the host.
ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/come_here_trials.py
  scripts/replay_ladder.py
  scripts/analyze_trials.py
  scripts/eval_commands.py
  scripts/object_trials.py
  scripts/fault_trials.py
  scripts/size_rule_check.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY data DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(robot_eval_unit test)
endif()

ament_package()
