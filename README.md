# ROS 2 Differential Drive Autonomous Robot

A four-wheel differential-drive mobile robot simulation built with **ROS 2 Jazzy**, **Gazebo Harmonic (Gazebo Sim 8)**, **ros2_control**, **robot_localization (EKF)**, **SLAM Toolbox**, **Nav2**, **RViz2**, and **Python (`rclpy`)**.

The robot spawns into Gazebo with a 360° 2D LiDAR and a 50 Hz IMU, fuses wheel odometry with IMU heading via an Extended Kalman Filter (EKF), supports both **reactive directional obstacle avoidance** (using a custom `ObstacleStatus` message) and **full 2D SLAM mapping + Nav2 autonomous goal-based navigation** with AMCL localization and footprint-aware DWB planning.

---

## Table of Contents

1. [Project Overview](#1-project-overview)
2. [Robot Specifications & TF Tree](#2-robot-specifications--tf-tree)
3. [Repository Structure](#3-repository-structure)
4. [System Architecture](#4-system-architecture)
5. [ROS 2 Topics & Custom Interface](#5-ros-2-topics--custom-interface)
6. [Prerequisites & Installation](#6-prerequisites--installation)
7. [Workspace Setup & Build](#7-workspace-setup--build)
8. [Launching the Simulation](#8-launching-the-simulation)
9. [Mode 1: Reactive Obstacle Avoidance](#9-mode-1-reactive-obstacle-avoidance)
10. [Mode 2: 2D SLAM Mapping & Nav2 Autonomous Navigation](#10-mode-2-2d-slam-mapping--nav2-autonomous-navigation)
11. [Running Automated Tests](#11-running-automated-tests)
12. [Useful Debugging & Troubleshooting](#12-useful-debugging--troubleshooting)
13. [Current Limitations & Future Roadmap](#13-current-limitations--future-roadmap)

---

## 1. Project Overview

### Key Capabilities
- Four-wheel differential-drive URDF robot (`distance_robot`) with visual, collision, and balanced inertial geometry (center of mass balanced across front/rear axles + sphere wheel collisions for `~1 mm` in-place spin stability).
- Full `gz_ros2_control` integration with `joint_state_broadcaster` and `diff_drive_base_controller` using stamped velocity commands (`geometry_msgs/msg/TwistStamped`).
- Deterministic event-driven launch sequence: waits for Gazebo `/clock` → spawns robot → activates `joint_state_broadcaster` → activates `diff_drive_base_controller`.
- **Sensor Fusion (EKF):** Bridges a 50 Hz Gazebo IMU (`/imu`) and fuses drift-free IMU yaw with wheel linear velocities via `robot_localization`'s `ekf_filter_node` (`/odometry/filtered`, `odom → base_link` at 30 Hz).
- **2D SLAM Mapping:** Standalone `slam.launch.py` using `slam_toolbox` (`online_async`) and a pre-built crisp map of `obstacle_course.sdf` (`maps/obstacle_course.pgm`/`.yaml`).
- **Nav2 Autonomous Goal Navigation:** Standalone `navigation.launch.py` with `map_server`, `amcl` localization, A* `NavfnPlanner`, footprint-aware `DWBLocalPlanner` (with reversing enabled to escape tight dead-ends), `velocity_smoother`, `collision_monitor`, and a dedicated `nav2.rviz` layout (`Fixed Frame: map`).
- **Reactive Obstacle Avoidance:** Custom `robot_interfaces/msg/ObstacleStatus` message connecting `directional_obstacle_detector` to parameter-gated `obstacle_avoidance_decision` (defaults to safe log-only mode unless `enable_movement:=true` is passed).
- Lightweight static obstacle course world (`obstacle_course.sdf`) with an outer arena, guide walls, center pillar, and narrow dead-end pocket for VM-friendly testing.

### Technology Stack

| Component | Version / Tool |
|---|---|
| Operating System | Ubuntu 24.04 LTS |
| ROS 2 Distribution | ROS 2 Jazzy |
| Simulator | Gazebo Harmonic (Gazebo Sim 8) |
| Visualization | RViz2 (`robot.rviz` & `nav2.rviz`) |
| Control Framework | `ros2_control` & `gz_ros2_control` |
| Sensor Fusion | `robot_localization` (`ekf_node`) |
| 2D SLAM | `slam_toolbox` (`online_async`) |
| Autonomous Navigation | `Nav2` (`amcl`, `nav2_map_server`, `NavfnPlanner`, `DWBLocalPlanner`, `collision_monitor`) |
| Build System | `colcon` / `ament_cmake` |
| Custom Nodes | Python (`rclpy`) |

---

## 2. Robot Specifications & TF Tree

Measured from [`src/robot_gazebo/urdf/robot.urdf`](src/robot_gazebo/urdf/robot.urdf) and [`src/robot_gazebo/config/diff_drive_controller.yaml`](src/robot_gazebo/config/diff_drive_controller.yaml):

| Specification | Value |
|---|---|
| Chassis (`base_link`) | `2.40 m × 1.35 m × 0.45 m` (`10.0 kg`, inertial origin `x = -0.1194 m` balancing front bumper/display) |
| Overall footprint (with bumper, display & wheels) | `~2.74 m` long (`x: -1.20` to `+1.54 m`) × `1.74 m` wide (`y: ±0.87 m`) |
| Nav2 footprint polygon (`base_link`) | `[[1.54, 0.87], [1.54, -0.87], [-1.20, -0.87], [-1.20, 0.87]]` (`+0.05 m` padding) |
| Wheel configuration | 4-wheel differential drive (`wheel_separation: 1.52 m`, `wheel_radius: 0.34 m`, sphere collisions with `mu1 = mu2 = 0.5`) |
| Velocity command type | `geometry_msgs/msg/TwistStamped` (`use_stamped_vel: true`, `cmd_vel_timeout: 0.5 s`) |
| Odometry fusion | `ekf_filter_node` (`30 Hz`, fuses `/diff_drive_base_controller/odom` `vx, vy` + `/imu` `yaw, vyaw` → `/odometry/filtered` & `odom → base_link`) |
| LiDAR mount (`lidar_link`) | Mounted on `top_platform` at `x = -0.15 m` (`1.69 m` behind the front display tip, `~1.00 m` above ground) |
| LiDAR specs | 360° FOV, 360 samples (~1° resolution), `0.12 m – 8.0 m` range, `10 Hz` |
| IMU mount (`imu_link`) | Mounted at `xyz = (0, 0, 0.235)` on `base_link`, `50 Hz`, bridged on `/imu` |

### TF Tree

```text
map                            (published by slam_toolbox during SLAM, or amcl during Nav2)
 └── odom                      (published by ekf_filter_node at 30 Hz)
      └── base_link
           ├── imu_link
           ├── front_bumper
           │    └── display_housing
           │         └── display_screen
           ├── top_platform
           │    └── lidar_link
           ├── front_left_wheel
           ├── front_right_wheel
           ├── rear_left_wheel
           └── rear_right_wheel
```

*(When running only `spawn_robot.launch.py` without SLAM or Nav2, the TF tree root is `odom`.)*

---

## 3. Repository Structure

```text
.
├── .gitignore
├── README.md
└── src/
    ├── robot_gazebo/
    │   ├── CMakeLists.txt
    │   ├── package.xml
    │   ├── README.md
    │   ├── config/
    │   │   ├── bridge.yaml                   # Gazebo <-> ROS 2 bridge (/scan, /imu, /clock)
    │   │   ├── diff_drive_controller.yaml    # ros2_control controller configuration (enable_odom_tf: false)
    │   │   ├── ekf.yaml                      # robot_localization EKF config (wheel vx + IMU yaw)
    │   │   ├── lidar_filter.yaml             # Optional box filter config (kept for reference)
    │   │   ├── nav2_params.yaml              # Nav2 stack parameters (AMCL, costmaps, DWB, collision_monitor)
    │   │   └── slam_params.yaml              # slam_toolbox online_async configuration
    │   ├── launch/
    │   │   ├── spawn_robot.launch.py         # Main simulation, EKF & obstacle detector launch file
    │   │   ├── slam.launch.py                # Standalone 2D SLAM Toolbox launch file
    │   │   └── navigation.launch.py          # Standalone Nav2 + AMCL + Map Server launch file
    │   ├── maps/
    │   │   ├── obstacle_course.pgm           # Saved 2D occupancy grid map of obstacle_course.sdf
    │   │   └── obstacle_course.yaml          # Map metadata (resolution: 0.05 m/cell)
    │   ├── rviz/
    │   │   ├── robot.rviz                    # Basic simulation RViz2 layout (Fixed Frame: odom)
    │   │   └── nav2.rviz                     # Nav2 RViz2 layout (Fixed Frame: map, costmaps, footprint, plan)
    │   ├── scripts/
    │   │   ├── wait_for_clock.py             # Waits for Gazebo /clock before spawning robot
    │   │   ├── directional_obstacle_detector.py  # /scan -> /obstacle_status node
    │   │   └── obstacle_avoidance_decision.py    # /obstacle_status -> cmd_vel reactive decision node
    │   ├── urdf/
    │   │   ├── robot.urdf                    # Robot links, joints, LiDAR, IMU & ros2_control plugin
    │   │   ├── add_collisions.py             # Helper script used when generating URDF collisions
    │   │   └── add_inertials.py              # Helper script used when generating URDF inertials
    │   ├── test/
    │   │   ├── test_directional_obstacle_detector.py   # Detector unit & validation tests
    │   │   ├── test_obstacle_avoidance_decision.py     # Decision safety & state-machine unit tests
    │   │   └── test_detector_decision_integration.py   # End-to-end ROS 2 node integration test
    │   └── worlds/
    │       ├── empty_with_sensors.sdf        # Empty world with Gazebo sensors & IMU systems
    │       └── obstacle_course.sdf           # Lightweight static 22 m x 18 m arena + dead-end test course
    │
    └── robot_interfaces/
        ├── CMakeLists.txt
        ├── package.xml
        └── msg/
            └── ObstacleStatus.msg            # Custom 4-sector obstacle status & distance message
```

---

## 4. System Architecture

```mermaid
flowchart LR
    GZ["Gazebo Harmonic\n(distance_robot + LiDAR + IMU)"]
    BRIDGE["ros_gz_bridge\n(/scan, /imu, /clock)"]
    EKF["ekf_filter_node\n(robot_localization)"]
    DET["directional_obstacle_detector\n(Python / rclpy)"]
    DEC["obstacle_avoidance_decision\n(Mode 1: Reactive, manual start)"]
    NAV2["Nav2 Stack\n(Mode 2: AMCL + Planner + DWB\n+ Smoother + Collision Monitor)"]
    SLAM["slam_toolbox\n(Mapping Mode, manual start)"]
    CTRL["gz_ros2_control\n(diff_drive_base_controller\n& joint_state_broadcaster)"]
    RSP["robot_state_publisher"]
    RVIZ["RViz2\n(robot.rviz / nav2.rviz)"]

    GZ -- "/scan, /imu, /world/empty/clock" --> BRIDGE
    BRIDGE -- "/scan" --> DET
    BRIDGE -- "/scan" --> NAV2
    BRIDGE -- "/scan" --> SLAM
    BRIDGE -- "/imu" --> EKF
    CTRL -- "/diff_drive_base_controller/odom" --> EKF
    EKF -- "/odometry/filtered, TF (odom->base_link)" --> NAV2
    EKF -- "TF (odom->base_link)" --> SLAM
    DET -- "/obstacle_status" --> DEC
    DEC -- "TwistStamped (Mode 1)" --> CTRL
    NAV2 -- "TwistStamped (Mode 2)" --> CTRL
    CTRL -- "wheel velocities" --> GZ
    CTRL -- "/joint_states" --> RSP
    RSP -- "/tf_static, /tf" --> RVIZ
    NAV2 -- "/map, costmaps, /plan" --> RVIZ
    BRIDGE -- "/scan" --> RVIZ
```

### Event-Driven Startup Sequence (`spawn_robot.launch.py`)
1. Starts Gazebo Harmonic, `robot_state_publisher`, `ros_gz_bridge`, `ekf_filter_node`, `directional_obstacle_detector`, `wait_for_clock`, and optionally `rviz2`.
2. When `wait_for_clock.py` confirms Gazebo `/clock` is advancing → spawns `distance_robot` into Gazebo.
3. When robot spawning succeeds → starts `joint_state_broadcaster`.
4. When `joint_state_broadcaster` activates → starts `diff_drive_base_controller`.

> **Safety Note:** Neither `obstacle_avoidance_decision.py`, `slam.launch.py`, nor `navigation.launch.py` is started automatically by `spawn_robot.launch.py`. Launch only **one** navigation/mapping mode at a time in a second terminal so nodes never compete over `/diff_drive_base_controller/cmd_vel` or the `map → odom` transform.

---

## 5. ROS 2 Topics & Custom Interface

### Active Topics

| Topic | Message Type | Publisher | Notes |
|---|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | `ros_gz_bridge` | Bridged from `/world/empty/clock` |
| `/scan` | `sensor_msgs/msg/LaserScan` | `ros_gz_bridge` | `SENSOR_DATA` (Best Effort) QoS, 10 Hz |
| `/imu` | `sensor_msgs/msg/Imu` | `ros_gz_bridge` | 50 Hz IMU orientation & angular velocity |
| `/diff_drive_base_controller/odom` | `nav_msgs/msg/Odometry` | `diff_drive_base_controller` | 50 Hz raw wheel odometry (`enable_odom_tf: false`) |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | `ekf_filter_node` | 30 Hz EKF fused odometry (wheel `vx, vy` + IMU `yaw, vyaw`) |
| `/obstacle_status` | `robot_interfaces/msg/ObstacleStatus` | `directional_obstacle_detector` | 4-sector statuses & minimum distances (`base_link` frame) |
| `/diff_drive_base_controller/cmd_vel` | `geometry_msgs/msg/TwistStamped` | `collision_monitor` (Nav2), `obstacle_avoidance_decision`, or teleop | Stamped velocity input (`use_stamped_vel: true`) |
| `/cmd_vel_nav`, `/cmd_vel_smoothed` | `geometry_msgs/msg/TwistStamped` | `controller_server`/`behavior_server`, `velocity_smoother` | Internal Nav2 stamped velocity pipeline |
| `/map` | `nav_msgs/msg/OccupancyGrid` | `map_server` or `slam_toolbox` | 2D occupancy grid map (`Transient Local`) |
| `/global_costmap/costmap`, `/local_costmap/costmap` | `nav_msgs/msg/OccupancyGrid` | `planner_server`, `controller_server` | Nav2 static + dynamic inflated costmaps |
| `/local_costmap/published_footprint` | `geometry_msgs/msg/PolygonStamped` | `controller_server` | Live `2.74 m × 1.74 m` robot safety footprint |
| `/plan` | `nav_msgs/msg/Path` | `planner_server` | Global A* path to current goal |
| `/initialpose`, `/goal_pose` | `PoseWithCovarianceStamped`, `PoseStamped` | RViz2 | Interactive AMCL pose estimate & Nav2 goal pose |
| `/joint_states` | `sensor_msgs/msg/JointState` | `joint_state_broadcaster` | Wheel joint states |
| `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` | `amcl`/`slam_toolbox`, `ekf_filter_node`, `robot_state_publisher` | `map → odom → base_link → sensors/wheels` |

### Custom Message: `robot_interfaces/msg/ObstacleStatus`

Defined in [`src/robot_interfaces/msg/ObstacleStatus.msg`](src/robot_interfaces/msg/ObstacleStatus.msg):

```text
string front
string left
string rear
string right

float32 front_distance
float32 left_distance
float32 rear_distance
float32 right_distance
```

Each directional status string is standardized to one of:
- `OBSTACLE` — closest valid reading is within that sector's threshold.
- `CLEAR` — closest valid reading is beyond that sector's threshold (open-space `+inf` LiDAR returns are mapped to `range_max = 8.0 m`).
- `UNKNOWN` — no valid readings were received in that sector (distance is set to `NaN` and is **never** treated as `CLEAR`).

---

## 6. Prerequisites & Installation

Install ROS 2 Jazzy and the required Gazebo, control, sensor-fusion, SLAM, and Nav2 packages on **Ubuntu 24.04**:

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-ros-gz \
  ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-robot-localization \
  ros-jazzy-slam-toolbox \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-nav2-map-server \
  ros-jazzy-rviz2 \
  ros-jazzy-teleop-twist-keyboard
```

---

## 7. Workspace Setup & Build

Clone this repository as your ROS 2 workspace (for example `~/ROS_Projects/differential_drive_ws`):

```bash
mkdir -p ~/ROS_Projects
cd ~/ROS_Projects
git clone https://github.com/GH0ST9s/ros2-gazebo-differential-drive-robot.git differential_drive_ws
cd ~/ROS_Projects/differential_drive_ws
```

Install any remaining ROS package dependencies:

```bash
source /opt/ros/jazzy/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

Build `robot_interfaces` and `robot_gazebo` in dependency order:

```bash
colcon build --packages-up-to robot_gazebo
source install/setup.bash
```

*(Optional: Add `--symlink-install` to `colcon build` so edits to Python scripts take effect without re-copying.)*

Verify the workspace overlay and custom interface:

```bash
ros2 pkg prefix robot_gazebo
ros2 interface show robot_interfaces/msg/ObstacleStatus
```

`ros2 pkg prefix robot_gazebo` should point to `.../differential_drive_ws/install/robot_gazebo`.

---

## 8. Launching the Simulation

In every new terminal, source ROS 2 Jazzy and your workspace:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ROS_Projects/differential_drive_ws/install/setup.bash
```

### Option A: Empty World with Basic RViz2 (default)

```bash
ros2 launch robot_gazebo spawn_robot.launch.py
```

### Option B: Obstacle Course with Nav2 RViz2 Layout

```bash
ros2 launch robot_gazebo spawn_robot.launch.py world:=obstacle_course.sdf rviz_config:=nav2.rviz
```

### Option C: Headless RViz2 (lowest CPU usage in VMs)

```bash
ros2 launch robot_gazebo spawn_robot.launch.py world:=obstacle_course.sdf use_rviz:=false
```

### Launch Arguments (`spawn_robot.launch.py`)

| Argument | Default | Description |
|---|---|---|
| `world` | `empty_with_sensors.sdf` | SDF filename inside `robot_gazebo/worlds/` (e.g. `obstacle_course.sdf`) |
| `use_rviz` | `true` | Set `false` to skip launching RViz2 and reduce CPU/GPU usage |
| `rviz_config` | `robot.rviz` | RViz2 config filename inside `robot_gazebo/rviz/` (`robot.rviz` or `nav2.rviz`) |

### Manual Keyboard Teleoperation

To drive the robot manually:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args \
  -p stamped:=true \
  -r cmd_vel:=/diff_drive_base_controller/cmd_vel
```

---

## 9. Mode 1: Reactive Obstacle Avoidance

### Running the Decision Node

**Safe Log-Only Mode (default — no velocity commands published):**

```bash
ros2 run robot_gazebo obstacle_avoidance_decision.py \
  --ros-args -p use_sim_time:=true
```

**Autonomous Movement Mode:**

```bash
ros2 run robot_gazebo obstacle_avoidance_decision.py \
  --ros-args -p use_sim_time:=true -p enable_movement:=true
```

*(Always pass `-p use_sim_time:=true` when running with Gazebo so sensor timeouts, turn durations, and `TwistStamped` headers stay synchronized with Gazebo's `/clock`.)*

### Directional Sectors (`directional_obstacle_detector.py`)

All valid LiDAR rays are transformed from `lidar_link` (`x = -0.15 m, y = 0.0 m`) into **`base_link`** so every distance is measured symmetrically around the robot's rotation pivot (`display_screen` max swept radius = `1.584 m`; rear chassis corners = `1.377 m`):

| Sector | Angular Range in `base_link` (`front_angle_deg = 30.0`) | Default Threshold |
|---|---|---|
| **Front** | `-30°` to `+30°` | `2.75 m` (`~1.21 m` static geometric gap ahead of the `1.54 m` front display tip) |
| **Left** | `+30°` to `+135°` | `1.85 m` (`~0.27 m` above the `1.584 m` max swept corner radius) |
| **Right** | `-135°` to `-30°` | `1.85 m` |
| **Rear** | `> +135°` or `< -135°` | `1.85 m` |

### Decision Logic & Safety Rules (`obstacle_avoidance_decision.py`)

1. **Startup wait (`WAIT FOR SENSOR DATA`):** Never moves before receiving the first valid `/obstacle_status` message.
2. **Stale sensor timeout & clock reset (`SENSOR TIMEOUT - STOP`):** Stops immediately and resets active maneuvers if `/obstacle_status` stops arriving for `> 0.5 s`. If simulation time jumps backward, clears `last_sensor_update` so a fresh post-reset scan is required before resuming.
3. **Input sanitization:** Any unrecognized status string, `UNKNOWN` status, `NaN`/`inf`, or non-positive distance is sanitized to `UNKNOWN` and never assumed safe.
4. **Forward driving (`MOVE FORWARD`):** Drives forward at `0.75 m/s` whenever `front == 'CLEAR'`.
5. **Active-turn & tail-swing safety (`TURN LEFT` / `TURN RIGHT`):** When the front is blocked:
   - Only considers sides that are `CLEAR` with distance `>= min_turn_side_clearance` (`2.00 m`) **and** verifies that both the **opposite side and rear** have known clearance `>= min_turn_body_clearance` (`1.60 m`, clearing the `1.377 m` rear-corner swing).
   - If both sides are safely clear, turns toward whichever side has greater open distance (with a `0.25 m` tie-break margin).
   - Continuously monitors the chosen turning side (`CLEAR` and `>= turn_side_abort_distance = 1.85 m`) **and** opposite-side/rear tail-swing clearance (`>= 1.60 m`) during an active turn; if either becomes unsafe or `UNKNOWN`, aborts to `STOP`, waits `turn_cooldown` (`0.5 s`), and re-evaluates.
   - Turns at `1.05 rad/s` for at least `0.5 s` until `front == 'CLEAR'` and `front_distance >= 3.05 m`.
6. **Narrow dead-end escape (`REVERSE`):** If Front, Left, and Right cannot safely move forward or turn (or if `max_turn_duration` of `6.0 s` expires in a tight corner) and `rear == 'CLEAR'` with `rear_distance >= 2.05 m` (`base_link` frame, `0.85 m` air gap behind the `1.20 m` tail):
   - Reverses at `-0.50 m/s` for at least `1.5 s` until Left or Right opens to `>= 2.00 m`, then turns out toward the open side (once tail-swing clearance is satisfied).
   - Immediately aborts to `STOP` if anything behind becomes unsafe (`< 2.05 m` or `UNKNOWN`).
   - Caps reverse duration at `max_reverse_duration` (`5.0 s`) and stops without entering an endless reverse loop if no escape opens.
7. **Fail-safe stop & shutdown brake (`STOP`):** Stops whenever safe motion cannot be guaranteed. Disables `rclpy`'s default SIGINT context teardown (`SignalHandlerOptions.NO`) so pressing `Ctrl+C` actively publishes a final zero-velocity `TwistStamped` stop command before exiting (backed up by `diff_drive_base_controller`'s `0.5 s` `cmd_vel_timeout`).
8. **Strict parameter validation:** Both nodes validate all ROS 2 parameters on startup and raise `ValueError` with a clear message if any threshold, offset, speed, duration, or angle is invalid.

### Tunable ROS 2 Parameters

**`directional_obstacle_detector.py`:**

| Parameter | Default | Validation / Description |
|---|---|---|
| `front_threshold` | `2.75` m | Must be `> 0`; front obstacle detection distance in `base_link` frame |
| `side_threshold` | `1.85` m | Must be `> 0`; Left, Right, and Rear obstacle detection distance in `base_link` frame |
| `front_angle_deg` | `30.0` deg | Must be in `(0, 135)`; half-angle of the front cone (`±30°`) |
| `lidar_offset_x` | `-0.15` m | Must be finite; `lidar_link` X offset in `base_link` (from `robot.urdf`) |
| `lidar_offset_y` | `0.0` m | Must be finite; `lidar_link` Y offset in `base_link` (from `robot.urdf`) |

**`obstacle_avoidance_decision.py`:**

| Parameter | Default | Validation / Description |
|---|---|---|
| `enable_movement` | `False` | Safety gate: `False` = log-only, `True` = publish `cmd_vel` |
| `linear_speed` | `0.75` m/s | Must be `> 0`; forward driving speed |
| `reverse_speed` | `-0.50` m/s | Must be `< 0`; reverse escape speed |
| `turn_speed` | `1.05` rad/s | Must be `> 0`; in-place turning speed |
| `front_clearance_distance` | `3.05` m | Must be `> 0`; minimum `base_link` front distance required to end a turn |
| `min_turn_side_clearance` | `2.0` m | Must be `> 0`; minimum side distance required to start turning toward that side |
| `turn_side_abort_distance` | `1.85` m | Must be `> 0` and `<= min_turn_side_clearance`; active-turn side abort threshold |
| `min_turn_body_clearance` | `1.60` m | Must be `> 0` and `<= min_turn_side_clearance`; opposite-side and rear tail-swing clearance required during turns |
| `minimum_turn_duration` | `0.5` s | Must be `> 0`; minimum time spent in a turn |
| `max_turn_duration` | `6.0` s | Must be `>= minimum_turn_duration`; max turn time before reverse/stop recovery |
| `rear_safety_distance` | `2.05` m | Must be `> 0`; minimum `base_link` rear clearance required to start/continue reversing |
| `reverse_exit_side_clearance` | `2.0` m | Must be `> 0`; side clearance needed to exit reverse and turn out |
| `minimum_reverse_duration` | `1.5` s | Must be `> 0`; minimum reverse time to avoid dead-end ping-pong |
| `max_reverse_duration` | `5.0` s | Must be `>= minimum_reverse_duration`; max reverse duration safety cap |
| `sensor_timeout` | `0.5` s | Must be `> 0`; max age of `/obstacle_status` before stopping |
| `turn_cooldown` | `0.5` s | Must be `>= 0`; pause after aborted maneuvers to prevent oscillation |
| `side_preference_margin` | `0.25` m | Must be `>= 0`; distance margin when choosing right over left |

Parameters can be overridden at runtime without editing code, for example:

```bash
ros2 run robot_gazebo obstacle_avoidance_decision.py \
  --ros-args -p use_sim_time:=true -p enable_movement:=true -p linear_speed:=0.5 -p turn_speed:=0.8
```

---

## 10. Mode 2: 2D SLAM Mapping & Nav2 Autonomous Navigation

### A. Building a New 2D Map with SLAM Toolbox

1. **Terminal 1 — Start Gazebo + RViz2:**
   ```bash
   source ~/ROS_Projects/differential_drive_ws/install/setup.bash
   ros2 launch robot_gazebo spawn_robot.launch.py world:=obstacle_course.sdf
   ```
2. **Terminal 2 — Start SLAM Toolbox (`online_async`):**
   ```bash
   source ~/ROS_Projects/differential_drive_ws/install/setup.bash
   ros2 launch robot_gazebo slam.launch.py
   ```
   In RViz2, change **Fixed Frame** to `map` and add a **Map** display on `/map`.
3. **Terminal 3 — Drive around the arena with teleop:**
   ```bash
   ros2 run teleop_twist_keyboard teleop_twist_keyboard \
     --ros-args -p stamped:=true -r cmd_vel:=/diff_drive_base_controller/cmd_vel
   ```
4. **Save the finished map** (then rebuild `robot_gazebo` so `install/` gets the new map):
   ```bash
   ros2 run nav2_map_server map_saver_cli \
     -f ~/ROS_Projects/differential_drive_ws/src/robot_gazebo/maps/obstacle_course \
     --ros-args -p use_sim_time:=true
   ```

### B. Autonomous Goal Navigation with Nav2

A pre-built map of `obstacle_course.sdf` is already included in [`src/robot_gazebo/maps/`](src/robot_gazebo/maps/).

1. **Terminal 1 — Start Gazebo + Nav2 RViz2 layout:**
   ```bash
   source ~/ROS_Projects/differential_drive_ws/install/setup.bash
   ros2 launch robot_gazebo spawn_robot.launch.py world:=obstacle_course.sdf rviz_config:=nav2.rviz
   ```
   *(RViz2 starts with `Fixed Frame: map`, so the viewport stays blank until Terminal 2 starts `map_server` and `amcl`.)*

2. **Terminal 2 — Start the Nav2 stack (AMCL + Map Server + Planner + Controller + Collision Monitor):**
   ```bash
   source ~/ROS_Projects/differential_drive_ws/install/setup.bash
   ros2 launch robot_gazebo navigation.launch.py
   ```
   Wait for both `lifecycle_manager_localization` and `lifecycle_manager_navigation` to report **`Managed nodes are active`**.

3. **Send autonomous goals in RViz2:**
   - AMCL initializes automatically at `(0.0, 0.0, 0.0)` matching spawn (you can manually re-align anytime with **2D Pose Estimate**).
   - Click **2D Goal Pose** in the top RViz2 toolbar, click any open white area on the map, and drag to choose the final heading.
   - Nav2 plans a global A* path (`/plan`), follows it with `DWBLocalPlanner` using the exact `2.74 m × 1.74 m` footprint, reverses out of tight dead-ends when spinning in place is blocked, and stops smoothly at the goal.
   - Press **`Ctrl+C`** in Terminal 2 at any time to stop the robot immediately.

### Key Nav2 Configuration Highlights ([`nav2_params.yaml`](src/robot_gazebo/config/nav2_params.yaml))

| Component | Setting | Purpose |
|---|---|---|
| `amcl` | `base_frame_id: base_link`, `set_initial_pose: true`, `alpha1/alpha2: 0.05` | Localizes on `/map` using `/scan` and trusts drift-free IMU+EKF yaw |
| `local_costmap` / `global_costmap` | `footprint: [[1.54, 0.87], [1.54, -0.87], [-1.20, -0.87], [-1.20, 0.87]]`, `inflation_radius: 1.40 m`, `inf_is_valid: true` | Exact rectangular collision boundary with `10 m × 10 m` local rolling window |
| `planner_server` | `NavfnPlanner` (`use_astar: true`, `allow_unknown: true`) | Fast A* global path planning across the occupancy grid |
| `controller_server` (`FollowPath`) | `DWBLocalPlanner` (`max_vel_x: 1.00 m/s`, `min_vel_x: -0.55 m/s`, `max_vel_theta: 1.20 rad/s`, `min_speed_xy: 0.12`, `min_speed_theta: 0.25`) | Evaluates forward, curved, and reverse trajectories against `ObstacleFootprint` without local-minimum stalling |
| `velocity_smoother` & `collision_monitor` | `enable_stamped_cmd_vel: true`, `stamp_smoothed_velocity_with_smoothing_time: True`, `cmd_vel_out_topic: /diff_drive_base_controller/cmd_vel` | Fresh `TwistStamped` velocity chain with `FootprintApproach` collision safety |

---

## 11. Running Automated Tests

Unit and ROS 2 node integration tests are registered with `ament_cmake_pytest` and run **without** requiring Gazebo:

```bash
cd ~/ROS_Projects/differential_drive_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to robot_gazebo
source install/setup.bash
colcon test --packages-select robot_gazebo --event-handlers console_direct+
colcon test-result --verbose
```

### Test Suites Included (`src/robot_gazebo/test/`)
- `test_directional_obstacle_detector.py` — unit tests for sector boundaries, `+inf` handling, `NaN`/`-inf`/out-of-range filtering, empty scans, and parameter validation.
- `test_obstacle_avoidance_decision.py` — unit tests for core decision & safety scenarios (forward, left/right turning, wider-side preference, active-turn side abort + anti-oscillation cooldown, dead-end reverse recovery, rear-blocked abort, sensor timeout & clock reset, `UNKNOWN`/malformed inputs, max turn/reverse caps, shutdown zero-velocity stop, and parameter validation).
- `test_detector_decision_integration.py` — deterministic `rclpy` node-to-node integration test (single scan publish → `/obstacle_status` → fresh `/diff_drive_base_controller/cmd_vel` across forward, right-turn, active-turn abort, and shutdown stop).

### Verification Summary
- **Automated unit & node integration tests:** `colcon test --packages-select robot_gazebo` passes **46/46 checks** (`0 errors, 0 failures`, isolated on `ROS_DOMAIN_ID=99`).
- **Physics & Odometry Fusion Verification (Gazebo Harmonic):**
  - Pure in-place spin (`vx = 0, wz = 0.8 rad/s`, `133°` rotation): **`0.001 m`** position drift (down from `0.48 m` prior to CoM balancing and sphere wheel collisions).
  - 12-waypoint SLAM mapping loop of `obstacle_course.sdf`: **`0.00°` EKF yaw error** vs. Gazebo ground truth at every waypoint and crisp 90° walls.
- **Live Nav2 Multi-Turn Verification (`obstacle_course.sdf`):**
  - Verified `map → odom → base_link` TF, `TwistStamped` QoS compatibility (`collision_monitor` → `diff_drive_base_controller`, `0` dropped stale commands), multi-turn goals across walls (`0.26 m` max AMCL error), and reverse escape out of the `2.70 m` dead-end alley.
- **Controlled Gazebo Braking Measurements (at `0.75 m/s` on flat ground in `empty_with_sensors.sdf`):**
  - Explicit `0.0 m/s` braking (3 trials): **`0.018 m` avg** (`0.015–0.023 m`, `0.115 s` sim time).
  - `cmd_vel_timeout = 0.5 s` coast + brake fallback (2 trials): **`0.356 m` avg** (`0.353–0.360 m`, `0.564 s` sim time).
  - End-to-end wall approach (`front_threshold = 2.75 m` in `base_link` frame): triggered at `2.679 m`, forward overshoot **`0.068 m`**, leaving **`1.038 m`** physical air gap ahead of `display_screen`, plus verified live zero-velocity stop on `SIGINT`.

---

## 12. Useful Debugging & Troubleshooting

Check active `ros2_control` controllers:
```bash
ros2 control list_controllers
```

Verify Nav2 lifecycle states and `TwistStamped` connection:
```bash
ros2 lifecycle get /amcl
ros2 lifecycle get /controller_server
ros2 lifecycle get /collision_monitor
ros2 topic info -v /diff_drive_base_controller/cmd_vel
```

Reset AMCL's pose estimate cleanly to `(0, 0, 0)` from the terminal:
```bash
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  "{header: {frame_id: 'map'}, pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}}"
```

Inspect live obstacle detection messages:
```bash
ros2 topic info -v /obstacle_status
ros2 topic echo /obstacle_status
```

Export the full TF tree diagram:
```bash
ros2 run tf2_tools view_frames
```

Teleport the robot into the red dead-end pocket in `obstacle_course.sdf` to test reverse escape:
```bash
gz service -s /world/empty/set_pose \
  --reqtype gz.msgs.Pose \
  --reptype gz.msgs.Boolean \
  --timeout 3000 \
  --req 'name: "distance_robot", position: {x: 12.3, y: 4.5, z: 0.65}, orientation: {x: 0, y: 0, z: 0, w: 1}'
```

Clean up any leftover Gazebo or Nav2 processes if a previous launch did not exit cleanly (prevents stale worlds or flickering `/clock` timeouts):
```bash
pkill -9 -f "[g]z sim"
pkill -f "[r]os_gz_bridge"
pkill -f "[e]kf_node"
pkill -f "[d]irectional_obstacle_detector"
pkill -f "[r]viz2"
```

---

## 13. Current Limitations & Future Roadmap

### Current Limitations
- **Simulation-only characterization:** Braking distances, wheel friction (`mu = 0.5`), EKF covariances, and Nav2 velocity limits were tuned in Gazebo Harmonic on flat ground. Physical hardware (ESP32 + motors) will have different inertia, tire traction, and IMU bias and must be re-calibrated before deployment.
- **2D planar sensing (`z ≈ 1.0 m`):** Low curbs, steps, or overhangs outside the horizontal LiDAR scan plane are not detected.
- **Global costmap stray scan speckles at higher turn speeds:** On slower VMs where Real Time Factor drops below `1.0`, brief TF/scan timing differences during fast rotation can leave a few faint speckles near walls on `/global_costmap/costmap` until the robot drives back within `8.0 m` to raytrace-clear them.
- **VM graphics overhead:** Running Gazebo GUI + RViz2 + Nav2 simultaneously without 3D hardware acceleration reduces Gazebo's Real Time Factor; pass `use_rviz:=false` when running headless tests.

### Implemented
- [x] Four-wheel differential-drive URDF model (balanced CoM, sphere wheel collisions, LiDAR, IMU)
- [x] Gazebo Harmonic simulation & `gz_ros2_control` integration (`TwistStamped`)
- [x] 50 Hz IMU + `robot_localization` EKF sensor fusion (`/odometry/filtered`, `odom → base_link`)
- [x] 360° GPU LiDAR integration & `ros_gz_bridge` setup
- [x] Custom `robot_interfaces/msg/ObstacleStatus` interface
- [x] Directional obstacle detector with standardized `OBSTACLE` / `CLEAR` / `UNKNOWN` statuses
- [x] Safe parameter-gated reactive obstacle avoidance with active-turn safety, timeout handling, parameter validation, and `-0.50 m/s` dead-end reverse recovery
- [x] Automated unit & ROS 2 integration test suite (`colcon test`, 46/46 checks passing)
- [x] Lightweight static obstacle course world (`obstacle_course.sdf`)
- [x] 2D SLAM Toolbox integration & saved occupancy grid map (`maps/obstacle_course.pgm`/`.yaml`)
- [x] AMCL localization & full Nav2 autonomous goal navigation (`navigation.launch.py`, `nav2_params.yaml`, `nav2.rviz`)

### Planned Next Milestones
- [ ] Python (`rclpy`) multi-waypoint patrol script using `nav2_simple_commander`
- [ ] Physical robot deployment using ESP32 & micro-ROS
