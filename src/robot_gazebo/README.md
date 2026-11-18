# ROS 2 Differential Drive Robot Simulation

A differential-drive mobile robot simulation built using **ROS 2 Jazzy**, **Gazebo Harmonic**, **URDF**, and **ros2_control**.

This project focuses on designing a robot model, simulating its physical behavior in Gazebo, integrating ROS 2 controllers, and controlling its movement through ROS 2 topics.

The project is being developed as part of a larger robotics learning project, with future plans to integrate LiDAR, obstacle detection, autonomous navigation, and physical hardware using ESP32 and micro-ROS.

## 1. Project Overview

The robot is modeled using URDF (Unified Robot Description Format) and simulated in Gazebo Harmonic.

The simulation includes:

- A four-wheel differential-drive robot model.
- URDF links and joints defining the robot's structure.
- Inertial properties for physical simulation.
- Collision geometry for interaction with the Gazebo environment.
- `gz_ros2_control` integration.
- Joint state broadcasting.
- Differential-drive velocity control.
- Odometry publishing.
- Keyboard-based robot teleoperation.

The robot can be spawned into a Gazebo world and controlled through ROS 2.

## 2. Technologies Used

| Technology | Purpose |
|---|---|
| Ubuntu 24.04 | Operating system |
| ROS 2 Jazzy | Robot middleware |
| Gazebo Harmonic | Robot simulation |
| URDF | Robot modeling |
| ros2_control | Robot controller framework |
| gz_ros2_control | Gazebo and ros2_control integration |
| Python | Helper scripts and ROS 2 tooling |
| RViz 2 | Robot visualization and state inspection |

## 3. Project Structure

```text
robot_gazebo/
├── config/
│   └── diff_drive_controller.yaml
│
├── launch/
│   └── spawn_robot.launch.py
│
├── scripts/
│
├── urdf/
│   ├── add_collisions.py
│   ├── add_inertials.py
│   └── robot.urdf
│
├── CMakeLists.txt
├── package.xml
├── .gitignore
└── README.md
```

### Important files

- **robot.urdf:** Defines the robot's links, joints, visual geometry, inertial properties, collision geometry, and Gazebo control plugin.
- **diff_drive_controller.yaml:** Configures the joint state broadcaster and differential-drive controller.
- **spawn_robot.launch.py:** Publishes the robot description, spawns the robot into Gazebo, and starts the controllers.
- **add_inertials.py:** Helper script used during the development of the robot model.
- **add_collisions.py:** Helper script used to add collision geometry to the robot model.

## 4. Prerequisites

The project was developed using:

- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Harmonic

Install the required ROS 2 and Gazebo packages:

```bash
sudo apt update

sudo apt install \
  ros-jazzy-ros-gz \
  ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-teleop-twist-keyboard
```

Source ROS 2 Jazzy:

```bash
source /opt/ros/jazzy/setup.bash
```

## 5. Setting Up the Workspace

Create a ROS 2 workspace:

```bash
mkdir -p ~/ROS_Projects/microros_ws/src
```

Navigate into the source directory:

```bash
cd ~/ROS_Projects/microros_ws/src
```

Clone this repository:

```bash
git clone <YOUR_GITHUB_REPOSITORY_URL>
```

Return to the workspace root:

```bash
cd ~/ROS_Projects/microros_ws
```

Install package dependencies:

```bash
rosdep update

rosdep install --from-paths src \
  --ignore-src \
  -r -y
```

## 6. Building the Package

Build the robot simulation package:

```bash
colcon build --packages-select robot_gazebo
```

Source the workspace:

```bash
source install/setup.bash
```

For subsequent terminal sessions, source both ROS 2 and the workspace:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ROS_Projects/microros_ws/install/setup.bash
```

## 7. Launching the Simulation

**Important:** Start an empty Gazebo world before spawning the robot. The world must be named `empty`, because the launch file uses that world name.

### Terminal 1: Start Gazebo

```bash
source /opt/ros/jazzy/setup.bash

gz sim -r empty.sdf
```

Make sure the simulation is running and not paused.

### Terminal 2: Spawn the robot

```bash
source /opt/ros/jazzy/setup.bash
source ~/ROS_Projects/microros_ws/install/setup.bash

ros2 launch robot_gazebo spawn_robot.launch.py
```

The launch file performs the following operations:

1. Reads the robot URDF.
2. Publishes the robot description using `robot_state_publisher`.
3. Spawns the robot into the Gazebo world.
4. Starts the joint state broadcaster.
5. Starts the differential-drive controller.

Wait for both controllers to activate successfully.

## 8. Verifying the Controllers

Open another terminal and source the environment:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ROS_Projects/microros_ws/install/setup.bash
```

Check the active controllers:

```bash
ros2 control list_controllers
```

The expected controllers are:

- `joint_state_broadcaster`
- `diff_drive_base_controller`

Both should show an `active` state.

## 9. Controlling the Robot

Install the keyboard teleoperation package if it is not already installed:

```bash
sudo apt install ros-jazzy-teleop-twist-keyboard
```

Run keyboard teleoperation:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args \
  -p stamped:=true \
  -r cmd_vel:=/diff_drive_base_controller/cmd_vel
```

Use the keyboard controls displayed in the terminal to move the robot.

The controller is configured to receive stamped velocity commands.

## 10. Checking Robot Topics

List the available ROS 2 topics:

```bash
ros2 topic list
```

Inspect joint states:

```bash
ros2 topic echo /joint_states --once
```

Inspect odometry:

```bash
ros2 topic echo /diff_drive_base_controller/odom --once
```

These topics help verify that the robot's joints and differential-drive controller are publishing state information.

## 11. Current Project Status

The following features have been implemented and tested:

- [x] ROS 2 workspace and package setup
- [x] Robot model creation using URDF
- [x] Inertial properties
- [x] Collision geometry
- [x] Gazebo model spawning
- [x] Gazebo and ros2_control integration
- [x] Joint state broadcaster
- [x] Differential-drive controller
- [x] Keyboard teleoperation
- [x] Odometry verification
- [x] Joint state verification

## 12. Future Development

The next development stages include:

- [ ] LiDAR sensor integration in Gazebo
- [ ] Obstacle detection
- [ ] Distance-based obstacle avoidance
- [ ] SLAM (Simultaneous Localization and Mapping)
- [ ] Autonomous navigation using Nav2
- [ ] ESP32 integration using micro-ROS
- [ ] Testing the control system on physical hardware

## 13. References

- [ROS 2 Documentation](https://docs.ros.org/en/jazzy/)
- [Gazebo Harmonic Documentation](https://gazebosim.org/docs/harmonic/)
- [ros2_control Documentation](https://control.ros.org/jazzy/)
- [gz_ros2_control Documentation](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html)

---

**Project:** ROS 2 Differential Drive Robot Simulation  
**ROS Distribution:** Jazzy  
**Simulator:** Gazebo Harmonic  
**Operating System:** Ubuntu 24.04
