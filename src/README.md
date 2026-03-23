# testbed_navigation

ROS2 Nav2 navigation package for the Testbed-T1.0.0 robot — ERIC Robotics Level 1 Assignment.

Each Nav2 component is brought up independently using separate launch files and parameter files, demonstrating modular plugin-based navigation without using the nav2_bringup convenience launcher.

---

## Package Structure

```
testbed_navigation/
├── launch/
│   ├── map_loader.launch.py       # Loads pre-built map via map_server
│   ├── localization.launch.py     # Runs AMCL for localization
│   └── navigation.launch.py       # Runs full Nav2 navigation stack
├── config/
│   ├── amcl_params.yaml           # AMCL particle filter parameters
│   └── nav2_params.yaml           # Nav2 planner, controller, costmap params
├── CMakeLists.txt
└── package.xml
```

---

## How to Launch

Launch in order, one terminal each. Wait for each to fully initialize before starting the next.

**Terminal 1 — Simulation**
```bash
ros2 launch testbed_bringup testbed_full_bringup.launch.py
```
Starts Gazebo with the testbed world, spawns the robot at (0.0, 5.0, 0.0), and opens Rviz.

**Terminal 2 — Map Loading**
```bash
ros2 launch testbed_navigation map_loader.launch.py
```
Loads `testbed_world.yaml` from the testbed_bringup package and publishes it on `/map` using the `map_server` plugin with transient local QoS durability.

**Terminal 3 — Localization**
```bash
ros2 launch testbed_navigation localization.launch.py
```
Starts AMCL seeded at the robot's known spawn point (x: 0.0, y: 5.0, yaw: 0.0). Uses a likelihood field laser model with 500–2000 particles to estimate the robot's position on the map.

**Terminal 4 — Navigation**
```bash
ros2 launch testbed_navigation navigation.launch.py
```
Brings up the full Nav2 stack: NavFn global planner, DWB local planner with 7 critics, behavior server, and BT navigator. Send goals using the **2D Goal Pose** tool in Rviz.

---

## Parameter Design

### AMCL (`amcl_params.yaml`)

AMCL uses a particle filter to localize the robot by comparing incoming laser scan data against the pre-built map.

- **Laser model**: `likelihood_field` — robust and computationally efficient for indoor environments
- **Particles**: 500 min, 2000 max — balances accuracy with CPU usage
- **Odometry model**: `diff` — appropriate for the differential drive Testbed robot
- **Initial pose**: seeded at spawn point (0.0, 5.0, 0.0) — eliminates need for manual 2D Pose Estimate in Rviz on every startup
- **transform_tolerance**: 1.0 — provides headroom for TF latency in simulation
- **alpha1–alpha4**: 0.2 — conservative odometry noise model to prevent particle divergence

### Nav2 (`nav2_params.yaml`)

- **Global planner**: NavFn/Dijkstra — reliable path planning across the full costmap
- **Local planner**: DWB with 7 critics — RotateToGoal, Oscillation, BaseObstacle, GoalAlign, PathAlign, PathDist, GoalDist
- **Controller frequency**: 20 Hz
- **Global costmap**: static_layer + obstacle_layer + inflation_layer
- **Local costmap**: 3×3m rolling window
- **Inflation radius**: 0.55m

---

## Problems Encountered and Solutions

### 1. ROS2 version incompatibility

The development machine ran Ubuntu 24.04 with ROS2 Jazzy, while the assignment requires ROS2 Humble (Ubuntu 22.04). These are not compatible and cannot be mixed on the same system.

**Solution:** Used Docker with the `osrf/ros:humble-desktop-full` image, which includes Gazebo 11, Rviz2, and Nav2 pre-installed. The workspace was mounted into the container so source files persist on the host filesystem. The `.bashrc` inside the container was configured to automatically source both the ROS2 Humble underlay and the workspace overlay on every terminal session.

---

### 2. testbed_full_bringup.launch.py indentation error

The starter repo's `testbed_full_bringup.launch.py` had every line indented by two extra spaces, causing Python to throw an `IndentationError` on launch:

```
IndentationError: unexpected indent (testbed_full_bringup.launch.py, line 2)
```

**Solution:** Used `sed` to strip the leading two spaces from every line:

```bash
sed -i 's/^  //' /ros2_ws/src/l1-SinisterBlade23/testbed_bringup/launch/testbed_full_bringup.launch.py
```

---

### 3. nav2_recoveries plugin namespace renamed

The initial `nav2_params.yaml` used `nav2_recoveries/Spin`, `nav2_recoveries/BackUp`, and `nav2_recoveries/Wait` as plugin type strings. In Humble's Nav2, these were renamed to the `nav2_behaviors` namespace, causing a FATAL error at startup:

```
class nav2_recoveries/Spin does not exist. Declared types are nav2_behaviors/Spin
```

**Solution:** Updated all three plugin strings in `nav2_params.yaml` from `nav2_recoveries/*` to `nav2_behaviors/*`.

---

### 4. DWB controller crashed with no critics defined

The DWB local planner failed to configure because `nav2_params.yaml` had no critics list under the `FollowPath` controller block:

```
Couldn't load critics! Caught exception: No critics defined for FollowPath
```

**Solution:** Added the full standard critics list to the `FollowPath` section along with individual scale parameters:

```yaml
critics: ["RotateToGoal", "Oscillation", "BaseObstacle", "GoalAlign", "PathAlign", "PathDist", "GoalDist"]
```

---

### 5. Broken YAML indentation throughout nav2_params.yaml

The `nav2_params.yaml` file had no proper indentation — all parameters were at the top level, meaning ROS2 was silently ignoring most of the configuration. This caused the DWB controller to use default (often zero) values for velocity limits and other critical parameters.

**Solution:** Rewrote the entire `nav2_params.yaml` with correct two-space nested indentation. Each node's `ros__parameters` block, plugin definitions, and costmap layer configurations were properly nested.

---

### 6. Duplicate map_server conflict between launch files

`localization.launch.py` initially included its own `map_server` node alongside AMCL. When run after `map_loader.launch.py`, both launch files tried to manage the same `map_server` node through different lifecycle managers, causing the second one to fail:

```
Failed to change state for node: map_server
```

**Solution:** Removed the `map_server` node from `localization.launch.py` entirely. `map_loader.launch.py` is solely responsible for the map server lifecycle. AMCL subscribes to the `/map` topic that `map_server` publishes — there is no need to run it twice.

---

### 7. AMCL high covariance at startup

After each simulation restart, AMCL would initialize with the default pose (0.0, 0.0) while the robot actually spawns at (0.0, 5.0). This caused the particle cloud to start at the wrong location, resulting in very high covariance values (~19) and unreliable localization until the robot moved enough for the laser scan to pull particles to the correct location.

**Solution:** Identified the exact robot spawn coordinates from `spawn_testbed.launch.py` in the testbed_gazebo package, which explicitly sets `position = [0.0, 5.0, 0.0]`. Updated the `initial_pose` block in `amcl_params.yaml` to match. AMCL now converges within a few seconds of startup.

---

### 8. Rviz map not displaying (QoS mismatch)

After adding the Map display in Rviz, it showed `Status: Warn — No map received` even though `ros2 topic echo /map` confirmed the map was publishing correctly at 405×400 resolution.

**Solution:** `map_server` publishes with Transient Local QoS durability (latched), meaning it holds the message for late subscribers. Rviz's Map display defaults to Volatile QoS, which cannot receive latched messages. Changing the **Durability Policy** on the Rviz Map display from `Volatile` to `Transient Local` immediately resolved the issue.

---

## Verification

- Map loads correctly — 405×400 cells at 0.05 m/cell, origin at (-10.2, -9.94)
- AMCL localizes successfully — `/amcl_pose` publishes with converging covariance after startup
- TF tree is complete — `map → odom → base_footprint` chain publishing correctly
- Laser scan aligns with map walls in Rviz — confirming accurate localization
- Navigation goals accepted and executed — robot plans a path and drives to the goal
- All Nav2 nodes transition to active state — confirmed by lifecycle_manager INFO logs




Name: Rushil Kapoor
Contact number: +91 7834981952
Email Address: kapoorrushil11@gmail.com