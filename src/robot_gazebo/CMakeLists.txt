
cmake_minimum_required(VERSION 3.8)
project(robot_gazebo)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch urdf config worlds rviz
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
	scripts/wait_for_clock.py
        scripts/directional_obstacle_detector.py
        scripts/obstacle_avoidance_decision.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
