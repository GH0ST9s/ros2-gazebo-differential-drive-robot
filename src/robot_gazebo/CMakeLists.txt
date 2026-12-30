
cmake_minimum_required(VERSION 3.8)
project(robot_gazebo)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch urdf config worlds rviz maps
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/wait_for_clock.py
    scripts/directional_obstacle_detector.py
    scripts/obstacle_avoidance_decision.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)

  ament_add_pytest_test(
    test_directional_obstacle_detector
    test/test_directional_obstacle_detector.py
    TIMEOUT 30
    ENV ROS_DOMAIN_ID=99
  )

  ament_add_pytest_test(
    test_obstacle_avoidance_decision
    test/test_obstacle_avoidance_decision.py
    TIMEOUT 30
    ENV ROS_DOMAIN_ID=99
  )

  ament_add_pytest_test(
    test_detector_decision_integration
    test/test_detector_decision_integration.py
    TIMEOUT 30
    ENV ROS_DOMAIN_ID=99
  )
endif()

ament_package()
