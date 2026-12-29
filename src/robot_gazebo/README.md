# `robot_gazebo`

ROS 2 Jazzy + Gazebo Harmonic simulation, LiDAR obstacle detection, and safe obstacle-avoidance package for the four-wheel differential-drive robot (`distance_robot`).

For full setup, architecture, launch instructions, parameters, and automated test documentation, see the repository root [`README.md`](../../README.md).

## Package Contents

- `urdf/` — `robot.urdf` (links, joints, GPU LiDAR, `gz_ros2_control`) and URDF helper scripts.
- `config/` — `diff_drive_controller.yaml`, `bridge.yaml`, and optional `lidar_filter.yaml`.
- `worlds/` — `empty_with_sensors.sdf` and lightweight `obstacle_course.sdf`.
- `launch/` — `spawn_robot.launch.py` (supports `world:=...` and `use_rviz:=true|false`).
- `rviz/` — `robot.rviz` visualization configuration.
- `scripts/` — `wait_for_clock.py`, `directional_obstacle_detector.py`, and `obstacle_avoidance_decision.py`.
- `test/` — `ament_cmake_pytest` unit and ROS 2 node integration tests.

## Quick Build & Test

```bash
cd ~/ROS_Projects/differential_drive_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to robot_gazebo
source install/setup.bash
colcon test --packages-select robot_gazebo --event-handlers console_direct+
colcon test-result --verbose
```
