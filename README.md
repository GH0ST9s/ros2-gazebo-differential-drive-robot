# ROS 2 Differential Drive Autonomous Robot

A four-wheel differential-drive mobile robot simulation built with **ROS 2 Jazzy**, **Gazebo Harmonic (Gazebo Sim 8)**, **ros2_control**, **RViz2**, and **Python (`rclpy`)**.

The robot spawns into Gazebo with a 360° 2D LiDAR sensor, classifies nearby obstacles across four directional sectors, publishes a custom ROS 2 `ObstacleStatus` interface, and navigates obstacle courses autonomously—including safe reverse-and-turn recovery out of narrow dead-ends.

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
9. [Obstacle-Avoidance Behavior & Parameters](#9-obstacle-avoidance-behavior--parameters)
10. [Running Automated Tests](#10-running-automated-tests)
11. [Useful Debugging & Troubleshooting](#11-useful-debugging--troubleshooting)
12. [Current Limitations & Future Roadmap](#12-current-limitations--future-roadmap)

---

## 1. Project Overview

### Key Capabilities
- Four-wheel differential-drive URDF robot (`distance_robot`) with visual, collision, and inertial geometry.
- Full `gz_ros2_control` integration with `joint_state_broadcaster` and `diff_drive_base_controller` using stamped velocity commands (`geometry_msgs/msg/TwistStamped`).
- Deterministic event-driven launch sequence: waits for Gazebo `/clock` → spawns robot → activates `joint_state_broadcaster` → activates `diff_drive_base_controller`.
- 360° GPU LiDAR bridged from Gazebo to ROS 2 (`/scan`) and visualized in RViz2.
- Custom `robot_interfaces/msg/ObstacleStatus` message connecting perception (`directional_obstacle_detector`) to planning (`obstacle_avoidance_decision`).
- Parameter-gated autonomous obstacle avoidance (defaults to safe log-only mode unless `enable_movement:=true` is explicitly passed).
- Lightweight static obstacle course world (`obstacle_course.sdf`) with an outer arena, guide walls, center obstacle, and narrow dead-end pocket for VM-friendly testing.

### Technology Stack

| Component | Version / Tool |
|---|---|
| Operating System | Ubuntu 24.04 LTS |
| ROS 2 Distribution | ROS 2 Jazzy |
| Simulator | Gazebo Harmonic (Gazebo Sim 8) |
| Visualization | RViz2 |
| Control Framework | `ros2_control` & `gz_ros2_control` |
| Build System | `colcon` / `ament_cmake` |
| Node Implementation | Python (`rclpy`) |

---

## 2. Robot Specifications & TF Tree

Measured from [`src/robot_gazebo/urdf/robot.urdf`](src/robot_gazebo/urdf/robot.urdf) and [`src/robot_gazebo/config/diff_drive_controller.yaml`](src/robot_gazebo/config/diff_drive_controller.yaml):

| Specification | Value |
|---|---|
| Chassis (`base_link`) | `2.40 m × 1.35 m × 0.45 m` (`10.0 kg`) |
| Overall footprint (with bumper, display & wheels) | `~2.74 m` long (`x: -1.20` to `+1.54 m`) × `1.74 m` wide (`y: ±0.87 m`) |
| Wheel configuration | 4-wheel differential drive (`wheel_separation: 1.52 m`, `wheel_radius: 0.34 m`) |
| Velocity command type | `geometry_msgs/msg/TwistStamped` (`use_stamped_vel: true`, `cmd_vel_timeout: 0.5 s`) |
| LiDAR mount (`lidar_link`) | Mounted on `top_platform` at `x = -0.15 m` (`1.69 m` behind the front display tip, `~1.00 m` above ground) |
| LiDAR specs | 360° FOV, 360 samples (~1° resolution), `0.12 m – 8.0 m` range, `10 Hz` |

### TF Tree

```text
odom
 └── base_link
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
    │   │   ├── bridge.yaml                   # Gazebo <-> ROS 2 bridge (/scan, /clock)
    │   │   ├── diff_drive_controller.yaml    # ros2_control controller configuration
    │   │   └── lidar_filter.yaml             # Optional box filter config (kept for reference)
    │   ├── launch/
    │   │   └── spawn_robot.launch.py         # Main simulation & perception launch file
    │   ├── rviz/
    │   │   └── robot.rviz                    # Preconfigured RViz2 layout (Fixed Frame: odom)
    │   ├── scripts/
    │   │   ├── wait_for_clock.py             # Waits for Gazebo /clock before spawning robot
    │   │   ├── directional_obstacle_detector.py  # /scan -> /obstacle_status node
    │   │   └── obstacle_avoidance_decision.py    # /obstacle_status -> cmd_vel decision node
    │   ├── urdf/
    │   │   ├── robot.urdf                    # Robot links, joints, LiDAR & ros2_control plugin
    │   │   ├── add_collisions.py             # Helper script used when generating URDF collisions
    │   │   └── add_inertials.py              # Helper script used when generating URDF inertials
    │   ├── test/
    │   │   ├── test_directional_obstacle_detector.py   # Detector unit & validation tests
    │   │   ├── test_obstacle_avoidance_decision.py     # Decision safety & state-machine unit tests
    │   │   └── test_detector_decision_integration.py   # End-to-end ROS 2 node integration test
    │   └── worlds/
    │       ├── empty_with_sensors.sdf        # Empty world with Gazebo sensors system
    │       └── obstacle_course.sdf           # Lightweight static arena + dead-end test course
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
    GZ["Gazebo Harmonic\n(distance_robot + GPU LiDAR)"]
    BRIDGE["ros_gz_bridge\n(/scan, /clock)"]
    DET["directional_obstacle_detector\n(Python / rclpy)"]
    DEC["obstacle_avoidance_decision\n(Python / rclpy, manual start)"]
    CTRL["gz_ros2_control\n(diff_drive_base_controller\n& joint_state_broadcaster)"]
    RSP["robot_state_publisher"]
    RVIZ["RViz2\n(optional)"]

    GZ -- "/scan, /world/empty/clock" --> BRIDGE
    BRIDGE -- "/scan (LaserScan)" --> DET
    BRIDGE -- "/clock" --> DEC
    BRIDGE -- "/clock" --> RSP
    DET -- "/obstacle_status (ObstacleStatus)" --> DEC
    DEC -- "/diff_drive_base_controller/cmd_vel (TwistStamped)" --> CTRL
    CTRL -- "wheel velocities" --> GZ
    CTRL -- "/joint_states, /tf, /odom" --> RSP
    RSP -- "/tf, /tf_static" --> RVIZ
    BRIDGE -- "/scan" --> RVIZ
```

### Event-Driven Startup Sequence (`spawn_robot.launch.py`)
1. Starts Gazebo Harmonic, `robot_state_publisher`, `ros_gz_bridge`, `directional_obstacle_detector`, `wait_for_clock`, and optionally `rviz2`.
2. When `wait_for_clock.py` confirms Gazebo `/clock` is advancing → spawns `distance_robot` into Gazebo.
3. When robot spawning succeeds → starts `joint_state_broadcaster`.
4. When `joint_state_broadcaster` activates → starts `diff_drive_base_controller`.

> **Safety Note:** `obstacle_avoidance_decision.py` is **not** started automatically by `spawn_robot.launch.py`. You launch it manually in a second terminal so the robot never moves unexpectedly on startup.

---

## 5. ROS 2 Topics & Custom Interface

### Active Topics

| Topic | Message Type | Publisher | Notes |
|---|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | `ros_gz_bridge` | Bridged from `/world/empty/clock` |
| `/scan` | `sensor_msgs/msg/LaserScan` | `ros_gz_bridge` | `SENSOR_DATA` (Best Effort) QoS, 10 Hz |
| `/obstacle_status` | `robot_interfaces/msg/ObstacleStatus` | `directional_obstacle_detector` | 4-sector statuses & minimum distances |
| `/diff_drive_base_controller/cmd_vel` | `geometry_msgs/msg/TwistStamped` | `obstacle_avoidance_decision` or teleop | Stamped velocity input (`use_stamped_vel: true`) |
| `/diff_drive_base_controller/odom` | `nav_msgs/msg/Odometry` | `diff_drive_base_controller` | 50 Hz wheel odometry |
| `/joint_states` | `sensor_msgs/msg/JointState` | `joint_state_broadcaster` | Wheel joint states |
| `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` | `diff_drive_base_controller`, `robot_state_publisher` | Robot & odometry transforms |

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

Install ROS 2 Jazzy and the required Gazebo / control / visualization packages on **Ubuntu 24.04**:

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-ros-gz \
  ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers \
  ros-jazzy-robot-state-publisher \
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

### Option A: Empty World with RViz2 (default)

```bash
ros2 launch robot_gazebo spawn_robot.launch.py
```

### Option B: Lightweight Static Obstacle Course (recommended for VMs)

```bash
ros2 launch robot_gazebo spawn_robot.launch.py world:=obstacle_course.sdf use_rviz:=false
```

### Launch Arguments

| Argument | Default | Description |
|---|---|---|
| `world` | `empty_with_sensors.sdf` | SDF filename inside `robot_gazebo/worlds/` (e.g. `obstacle_course.sdf`) |
| `use_rviz` | `true` | Set `false` to skip launching RViz2 and reduce CPU/GPU usage |

### Manual Keyboard Teleoperation

To drive the robot manually instead of running autonomous avoidance:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args \
  -p stamped:=true \
  -r cmd_vel:=/diff_drive_base_controller/cmd_vel
```

---

## 9. Obstacle-Avoidance Behavior & Parameters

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

## 10. Running Automated Tests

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

### Verification Scope
- **Automated unit & node integration tests:** Run via `colcon test --packages-select robot_gazebo` without Gazebo (`43` pytest cases: fast, deterministic logic and ROS 2 messaging checks on isolated `ROS_DOMAIN_ID=99`).
- **Controlled Gazebo braking & wall-approach measurements (at `0.75 m/s` on flat ground in `empty_with_sensors.sdf`):**
  - Explicit `0.0 m/s` braking (3 trials): **`0.018 m` avg** (`0.015–0.023 m`, `0.115 s` sim time).
  - `cmd_vel_timeout = 0.5 s` coast + brake fallback (2 trials): **`0.356 m` avg** (`0.353–0.360 m`, `0.564 s` sim time).
  - End-to-end wall approach (`front_threshold = 2.75 m` in `base_link` frame): triggered at `2.679 m`, forward overshoot after trigger **`0.068 m`**, leaving **`1.038 m`** physical air gap between the `display_screen` tip and the wall, and verified live `Published zero-velocity stop command.` on `SIGINT`.

---

## 11. Useful Debugging & Troubleshooting

Check active `ros2_control` controllers:
```bash
ros2 control list_controllers
```

Inspect live obstacle detection messages:
```bash
ros2 topic info -v /obstacle_status
ros2 topic echo /obstacle_status
```

Inspect live velocity commands:
```bash
ros2 topic info -v /diff_drive_base_controller/cmd_vel
ros2 topic echo /diff_drive_base_controller/cmd_vel
```

Export the TF tree diagram:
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

Clean up any leftover Gazebo server processes if a previous launch did not exit cleanly (prevents stale worlds or flickering `/clock` timeouts):
```bash
pkill -9 -f "[g]z sim"
pkill -f "[r]os_gz_bridge"
pkill -f "[d]irectional_obstacle_detector"
pkill -f "[r]viz2"
```

---

## 12. Current Limitations & Future Roadmap

### Current Limitations
- **Skid-steer turning envelope & 4-sector approximation:** Transforming LiDAR rays to `base_link` (`0, 0`) makes the rigid-body swept radius uniform (`1.584 m` max front corner; `1.377 m` rear corners), and `min_turn_body_clearance` (`1.60 m`) + `turn_side_abort_distance` (`1.85 m`) add real margin. However, four-wheel skid steering still shifts the instantaneous center of rotation under tire slip, and 4 coarse sectors remain an approximation compared to full polygon costmap collision checking in Nav2.
- **Simulation-only braking characterization:** The `0.018 m` explicit braking and `0.068 m` wall-approach overshoot values above were measured in Gazebo Harmonic on flat ground (`diff_drive_controller.yaml` sets no acceleration/deceleration limits). Real physical hardware (ESP32 + motors) will have different inertia, tire traction, and braking curves and must be re-measured before hardware deployment.
- **Reactive navigation only:** The robot reacts to immediate 2D LiDAR scans without global mapping, localization, or goal-based path planning yet.
- **2D planar sensing (`z ≈ 1.0 m`):** Low curbs, steps, or overhead overhangs outside the LiDAR scan plane are not detected.
- **VM graphics overhead:** Running Gazebo GUI + RViz2 simultaneously without 3D hardware acceleration can reduce Gazebo's Real Time Factor; pass `use_rviz:=false` and use `obstacle_course.sdf` for smoother performance in VMs.

### Implemented
- [x] Four-wheel differential-drive URDF model (visual, collision, inertial)
- [x] Gazebo Harmonic simulation & `gz_ros2_control` integration
- [x] Odometry, joint states, TF tree, and RViz2 visualization
- [x] 360° GPU LiDAR integration & `ros_gz_bridge` setup
- [x] Custom `robot_interfaces/msg/ObstacleStatus` interface
- [x] Directional obstacle detector with standardized `OBSTACLE` / `CLEAR` / `UNKNOWN` statuses
- [x] Safe parameter-gated autonomous obstacle avoidance with active-turn safety, timeout handling, parameter validation, and `-0.50 m/s` dead-end reverse recovery
- [x] Automated unit & ROS 2 integration test suite (`colcon test`)
- [x] Lightweight static obstacle course world (`obstacle_course.sdf`)

### Planned Next Milestones
- [ ] SLAM Toolbox integration & mapping the Gazebo environment
- [ ] Saving and loading 2D occupancy grid maps
- [ ] Localization using AMCL
- [ ] Nav2 integration & goal-based autonomous navigation
- [ ] Physical robot deployment using ESP32 & micro-ROS
