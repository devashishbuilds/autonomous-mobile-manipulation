cmake_minimum_required(VERSION 3.8)
project(tiago_exam)

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

install(
  DIRECTORY
    launch
    config
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/auto_localize.py
    scripts/head_down.py
    scripts/tuck_arm.py
    scripts/task2_full_v2.py
    scripts/task3_reach.py
    scripts/task3_pick.py
    scripts/task3_place.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_auto_package()