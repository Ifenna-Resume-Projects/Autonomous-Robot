# System Guide: ROS 2 Jazzy C++ Autonomous Mobile Robot

This guide explains how the robot works as a whole, how each part was built and
tested, the problems found along the way, and what could be improved next. The
roadmap it follows is in [PROJECT_PLAN.md](PROJECT_PLAN.md).

**Contents**
1. [What the system does](#1-what-the-system-does)
2. [Running it](#2-running-it)
3. [Architecture](#3-architecture)
4. [How each part works](#4-how-each-part-works)
5. [How it was built, milestone by milestone](#5-how-it-was-built-milestone-by-milestone)
6. [Problems found and how they were fixed](#6-problems-found-and-how-they-were-fixed)
7. [Testing](#7-testing)
8. [Decisions that differ from the plan](#8-decisions-that-differ-from-the-plan)
9. [Areas for improvement](#9-areas-for-improvement)
10. [File map](#10-file-map)

---

## 1. What the system does

A simulated two-wheeled robot drives itself around a 10 m × 10 m room with
obstacles that are chosen to be hard for any single sensor:

| Obstacle | Height | Seen by the 2D LiDAR (scans at 0.12 m)? | Seen by the depth camera (0.45 m, tilted down)? |
|---|---|---|---|
| Walls | 1.0 m | yes | yes |
| Low blocks | 0.18 m | **yes** | filtered out of the camera layer (below 0.30 m) |
| Table top | 0.35–0.45 m, on four thin legs | **only the legs** | **yes** |

The robot is 0.45 m tall, so it cannot drive under the table. Only by fusing
both sensors does it know where it can and cannot go.

The robot can:
- build a map of the room (SLAM), or localise on a saved map (AMCL);
- plan and follow paths to goals while avoiding all three obstacle types;
- patrol a list of waypoints, retrying failed ones and skipping occupied ones;
- stop path following and back away if something appears right in front of it;
- stop before a collision even if the planner is wrong or a sensor goes silent.

### Headline results (all measured in the headless simulation)

| What | Result |
|---|---|
| Point cloud filter | ~300,000 points in → ~560 out at 14 Hz (camera runs at 15 Hz); floor fully removed |
| EKF vs wheel odometry after a 1 m open-loop square | EKF within **3 mm / 0.1°** of ground truth; wheel odometry off by 0.45 m / 42° (wheel slip) |
| SLAM after a 146 s loop of the room | within **1.4 mm / 0.2°** of ground truth |
| Camera fusion A/B: table front edge in the costmap | **10/40** cells lethal with LiDAR + camera, **0/40** with LiDAR only |
| Patrol lap (6 waypoints) | 6/6 reached in 128 s |
| Blocked waypoint | skipped after one attempt; the other 5 of 6 reached |
| Commanded straight at the table top, bypassing Nav2's planner | stopped 0.24 m away, 3 of 3 runs |
| Camera data frozen while driving | robot stopped |
| Whole robot restarted mid-patrol | patrol resumed, 6/6 reached |
| Ctrl-C during a goal | Nav2 cancelled the goal 20 ms later; robot stopped |
| Proximity guard | box dropped 0.45 m ahead → guard fired at 0.34 m → backed up → replanned → goal reached |
| `colcon test`, locally and in CI | **124 tests, 0 failures** |

---

## 2. Running it

### Build

```bash
cd ~/resume-projects/Autonomous-Robot
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/setup.bash
```

The C++ packages default to a **Release** build (see [6.1](#61-the-filter-ran-at-16-hz-instead-of-15-hz)).

### Run the whole system

```bash
# Gazebo + EKF + perception + Nav2 (AMCL on the saved map) + RViz
ros2 launch bringup robot.launch.py

# Same, but build the map live with slam_toolbox
ros2 launch bringup robot.launch.py slam:=true

# No windows (Gazebo server only, sensors still render off-screen)
ros2 launch bringup robot.launch.py headless:=true rviz:=false
```

In RViz, use **Nav2 Goal** to send a goal. To patrol, in a second terminal:

```bash
ros2 launch autonomy autonomy.launch.py              # patrol forever
ros2 launch autonomy autonomy.launch.py max_loops:=1 # one lap
```

### Run the parts on their own

```bash
ros2 launch bringup sim.launch.py headless:=true      # Gazebo, bridge, robot_state_publisher, EKF, scan self-filter
ros2 launch perception perception.launch.py           # point cloud filter in a component container
ros2 launch navigation slam.launch.py                 # slam_toolbox only
ros2 launch navigation navigation.launch.py slam:=false
```

### Make a new map

```bash
ros2 launch bringup robot.launch.py slam:=true
# Drive around the whole room. The remap sends commands through the collision monitor.
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_nav
ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap \
  "{name: {data: '$PWD/src/navigation/maps/obstacle_course'}}"
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$PWD/src/navigation/maps/obstacle_course'}"
```

### Run the tests

```bash
colcon test && colcon test-result --verbose
```

---

## 3. Architecture

### 3.1 Data flow

```mermaid
flowchart LR
  subgraph GZ[Gazebo Harmonic]
    LIDAR[gpu_lidar 10 Hz]
    CAM[rgbd_camera 15 Hz]
    IMU[imu 100 Hz]
    DD[diff-drive plugin]
  end

  BR[ros_gz_bridge]
  LIDAR --> BR
  CAM --> BR
  IMU --> BR
  DD -- odom, joint_states --> BR
  BR -- /cmd_vel --> DD

  BR -- /scan_raw --> SF[ScanSelfFilterComponent<br/>C++]
  SF -- /scan --> SLAM
  SF -- /scan --> AMCL
  SF -- /scan --> CM
  SF -- /scan --> GUARD
  SF -- /scan --> COL
  PF -- /camera/obstacles_filtered --> COL
  BR -- /camera/points --> PF[PointCloudFilterComponent<br/>C++ composable node]
  PF -- /camera/obstacles_filtered --> CM
  BR -- /odom --> EKF[robot_localization EKF]
  BR -- /imu --> EKF
  BR -- /joint_states --> RSP[robot_state_publisher]

  EKF -- TF odom→base_footprint --> TF[(TF tree)]
  RSP -- TF robot links --> TF
  SLAM[slam_toolbox] -- TF map→odom, /map --> TF
  AMCL[AMCL + map_server] -- TF map→odom, /map --> TF

  subgraph NAV2[Nav2]
    CM[Costmaps<br/>static + VoxelLayer + inflation]
    PL[Planner: NavFn A*]
    CT[Controller: Regulated Pure Pursuit]
    BT[BT navigator<br/>+ IsObstacleTooClose plugin]
    BH[Behaviours: spin, back up, wait]
    GUARD[IsObstacleTooClose]
  end
  MM[MissionManagerNode<br/>C++ action client] -- NavigateToPose --> BT
  BT --> PL
  BT --> CT
  BT --> BH
  CT -- /cmd_vel_nav --> VS[Velocity smoother]
  BH -- /cmd_vel_nav --> VS
  VS -- /cmd_vel_smoothed --> COL[Collision monitor]
  COL -- /cmd_vel --> BR
```

SLAM and AMCL are alternatives: `slam:=true` runs slam_toolbox, while
`slam:=false` runs map_server + AMCL.

### 3.2 TF tree

```mermaid
flowchart TD
  map -- "slam_toolbox or AMCL" --> odom
  odom -- "EKF (robot_localization)" --> base_footprint
  base_footprint -- "fixed, z = 0.075" --> base_link
  base_link --> left_wheel_link
  base_link --> right_wheel_link
  base_link --> caster_link
  base_link --> laser_link
  base_link --> mast_link
  base_link --> camera_link
  camera_link --> camera_depth_optical_frame
  base_link --> imu_link
```

- **map → odom** is the correction that localisation applies for drift.
- **odom → base_footprint** is the smooth, continuous motion estimate from the EKF.
- **base_footprint** sits on the floor (z = 0). **base_link** sits at axle height (0.075 m).
- Each frame has exactly one parent. That's why the odometry child is `base_footprint`, not `base_link`.

### 3.3 Packages

| Package | Language | What it contains |
|---|---|---|
| `description` | URDF/Xacro | Robot model, sensors, Gazebo plugins, `display.launch.py` |
| `bringup` | Python launch, SDF | Obstacle-course world, bridge config, `sim.launch.py`, `robot.launch.py`, RViz config |
| `perception` | C++ | `PointCloudFilterComponent` and `ScanSelfFilterComponent`, each around a pure, unit-tested function; params, launch, tests |
| `navigation` | YAML, C++ | EKF, SLAM and Nav2 configs; saved map; `IsObstacleTooClose` BT plugin; custom behaviour tree; launch files; tests |
| `autonomy` | C++ | `MissionManagerNode` patrol manager, waypoints, launch; unit and integration tests |

---

## 4. How each part works

### 4.1 Robot model and simulation

**Robot** (`src/description/urdf/`):
- Body: 0.40 × 0.30 × 0.10 m; two 0.075 m-radius drive wheels; a low-friction rear caster.
- Sensors:
  - 2D LiDAR on the front bumper, 0.12 m above the floor: 360°, 720 beams, 0.12–12 m
  - RGB-D camera on a mast, 0.45 m up and pitched 0.10 rad down: 87° horizontal FOV, 640×480, 0.3–5 m
  - IMU at the turning centre, with Gaussian noise
- Gazebo plugins: `DiffDrive` turns `/cmd_vel` into wheel speeds and publishes wheel odometry; `JointStatePublisher` reports the wheel angles.

**World** (`src/bringup/worlds/obstacle_course.sdf`): the room described in
section 1, with physics at 250 Hz and the sensors rendered by ogre2.

**Bridge** (`src/bringup/config/gz_bridge.yaml`): `ros_gz_bridge` translates
Gazebo messages into ROS messages:
- **Gazebo → ROS:** `/clock`, `/odom`, `/joint_states`, `/scan_raw`, `/camera/points` and `/imu`
- **ROS → Gazebo:** `/cmd_vel`
- **Not bridged:** `/tf`, so the EKF is the only source of odom → base_footprint.

**`use_sim_time`**: every node follows the simulator clock on `/clock`. If
one node used the wall clock instead, its timestamps would not match the
sensors', and TF lookups would fail with "extrapolation" errors.

### 4.2 Perception

#### The LiDAR self-filter

From the front bumper, the laser sees the robot's own wheels. `perception::ScanSelfFilterComponent`
(`src/perception/src/scan_self_filter_component.cpp`) reads `/scan_raw` and publishes `/scan` without them.

- Beam i points at **a = angle_min + i · angle_increment**. With the laser at (lx, ly), the
  reading r lands at **x = lx + r·cos(a), y = ly + r·sin(a)** (polar to Cartesian coordinates).
- If (x, y) falls inside the robot's outline, the reading becomes **NaN**, meaning "no valid
  measurement". It must not become infinity, which means "I looked and saw nothing": the
  costmap would then clear space behind the wheel that the beam never reached.
- The laser's position comes from TF, once, because it is bolted on.

`sim.launch.py` starts it, so anything that uses the simulator gets a clean `/scan`.

#### The point cloud filter

**Problem:** the camera publishes about 300,000 points per frame at 15 Hz.
Nav2 would treat the floor as an obstacle, and that many points would slow the costmap.

**Solution:** `perception::PointCloudFilterComponent`
(`src/perception/src/pointcloud_filter_component.cpp`). For each incoming cloud it does four things, with steps 2 and 3 in a single pass over the points:

1. **Find the transform.** It looks up the camera-to-`base_footprint` transform *at
   the cloud's timestamp*, waiting at most 50 ms. If that fails, it logs a throttled warning and skips the frame.
2. **Transform every point.** It applies **p′ = R·p + t** to each point:
   - **R** is the 3×3 rotation built from the transform's quaternion. It undoes the camera's tilt.
   - **t** is the camera's position on the robot.

   After this step, z means "height above the floor", whatever the camera's tilt.
3. **Filter.** Steps 2 and 3 are both done by `filterCloud()` (`src/perception/src/cloud_filter.cpp`), a pure function that needs no running node, so it can be unit tested:
   - drop NaN/inf points (pixels where the camera saw nothing)
   - keep 0.05 m ≤ z ≤ 1.80 m (no floor, nothing above the robot's concern)
   - keep 0.25 m ≤ r ≤ 4.0 m, where **r = √(x² + y²)** is the horizontal distance. The
     code compares **r²** against the squared limits, which gives the same answer
     because both sides are positive, and saves a square root per point.
   - **voxel downsampling:** split space into 4 cm cubes and keep the **centroid** (average) of the points in each cube.
     - A point's cube index is `floor(x / 0.04)`. `floor` rounds toward −∞, so −0.01 → −1 and +0.01 → 0. A plain cast to `int` would wrongly put both in cube 0.
     - The three indices are packed into one 64-bit key, 21 bits each, after adding 2²⁰ so negative indices become positive. The key indexes an `unordered_map` of running sums.
4. **Publish** `/camera/obstacles_filtered` in `base_footprint`, with `SensorDataQoS` (best effort: a fresh frame matters more than a delivered old one). It publishes a `unique_ptr`, so with intra-process communication a subscriber in the same process gets the memory without a copy.

**Composable node:** the class is compiled into a shared library and
registered with `RCLCPP_COMPONENTS_REGISTER_NODE`.
- `perception.launch.py` loads it into `component_container_mt` with `use_intra_process_comms: true`.
- CMake also generates a standalone `pointcloud_filter_node` executable, which is handy for debugging.

### 4.3 State estimation: the EKF

`robot_localization`'s `ekf_node` (`src/navigation/config/ekf.yaml`) runs at
30 Hz and publishes `/odometry/filtered` and the odom → base_footprint transform.

**What an EKF does, in plain words:** it keeps a best guess of the robot's state (position, heading,
velocities) together with how uncertain that guess is (a covariance matrix **P**). It repeats two steps:
- **Predict:** move the guess forward in time with a motion model. Uncertainty grows.
- **Update:** when a sensor reading **z** arrives, blend it in. The blend weight is the Kalman gain
  **K = P Hᵀ (H P Hᵀ + R)⁻¹**, where **R** is the sensor's own covariance (its stated uncertainty):
  - a sensor with small R gets a large weight, and the estimate moves towards its reading
  - a sensor with large R gets a small weight
  - uncertainty shrinks after each update

**What is fused, and why:**

| Source | Values fused | Why |
|---|---|---|
| Wheel odometry `/odom` | vx, vy | Wheels measure forward speed well |
| IMU `/imu` | yaw rate, forward acceleration | The gyro measures rotation directly, including when wheels slip |

Two inputs from the plan are **not** fused, both because Gazebo reports zero covariance for them:
- **IMU absolute yaw:** Gazebo's IMU orientation is noiseless ground truth. Fusing it would give a perfect heading for free.
- **Wheel yaw rate:** robot_localization clamps a zero covariance to 1e-9 ("perfect"), which would drown out the gyro.

Gaussian noise was added to the simulated IMU, so its covariance is now real
(gyro σ = 0.002 rad/s, so σ² = 4×10⁻⁶).

**Result:** on an open-loop 1 m square, the wheels slipped in every turn, and the robot
turned about 12° less than commanded each time. Wheel odometry can't detect
slip, so it thought it had closed the square perfectly (0.45 m / 42° wrong).
The EKF, using the gyro, ended within 3 mm / 0.1° of ground truth.

### 4.4 Mapping: slam_toolbox

`slam_toolbox` (`src/navigation/config/mapper_params_online_async.yaml`)
builds a **pose graph**:
- **Nodes:** robot poses where scans were taken, one after every 0.25 m or 0.25 rad of motion.
- **Edges:** how those poses relate. Each new scan is aligned to recent ones by **scan matching**, a correlative search over small shifts and rotations.
- **Loop closure:** when the robot sees a place it saw before, a new edge is added, and the Ceres solver adjusts every pose to agree. This removes the drift that built up.
- The occupancy grid `/map` (5 cm cells) is drawn from the corrected poses.

In `asynchronous` mode, scans are processed when the CPU is free rather than
all of them in strict order. That suits a live robot.

**Lifecycle:** slam_toolbox is a lifecycle node (unconfigured → inactive →
active). A Nav2 `lifecycle_manager` configures and activates it. See [6.5](#65-slam_toolbox-stuck-in-inactive)
for why this isn't done with launch events.

The saved map is in `src/navigation/maps/`:
- `obstacle_course.yaml` / `.pgm`: the image map, used by AMCL
- `.posegraph` / `.data`: the serialised graph, which slam_toolbox can reload

### 4.5 Navigation: Nav2

All parameters are in `src/navigation/config/nav2_params.yaml`.

**Localisation (`slam:=false`): AMCL.** AMCL is a particle filter: 500–2000 guesses
("particles") of the robot's pose on the saved map.
1. When the robot moves, each particle moves too, with noise.
2. When a scan arrives, each particle is scored by how well the scan would line
   up with the map from that pose (the "likelihood field" model).
3. Particles are resampled in proportion to their scores, so good guesses multiply and bad ones disappear.
4. AMCL publishes map → odom so that odom → base_footprint lines up with the best estimate.

The initial pose is set to the origin, where the robot spawns and where the map starts.

**Costmaps** are grids of cost values: 0 = free, 253 = inscribed (the robot's centre can't
be there), 254 = lethal (an obstacle).
- **Local costmap:** a 4 m × 4 m window in `odom` that moves with the robot, used by the controller.
- **Global costmap:** the whole map in `map`, used by the planner.

Both stack these layers:
1. **Static layer** (global only): the saved or live `/map`.
2. **VoxelLayer:** a 3D grid where each 2D cell has a column of 16 voxels, 0.12 m tall each (1.92 m in total).
   - **Marking:** each sensor point between its source's min and max height marks the voxel it falls in.
   - **Clearing:** each ray from the sensor to its hit point clears the voxels it passes through (3D Bresenham).
   - A cell is lethal when at least one voxel in its column is marked (`mark_threshold: 0`).
   - Two sources:
     - `scan` (`/scan`, 0.05–0.30 m): low blocks and walls. `inf_is_valid: true` lets "no return" beams clear empty space.
     - `points` (`/camera/obstacles_filtered`, 0.30–1.80 m): table tops and overhangs. `sensor_frame: camera_link` makes its clearing rays start at the camera. Without it they would start at `base_footprint` on the floor, because that's the frame the filtered cloud is stamped in.
3. **Inflation layer:** spreads cost around obstacles so paths keep a margin.
   - For a cell at distance **d** from the nearest obstacle:
     **cost = 252 · e^(−k·(d − r_inscribed))**, with k = `cost_scaling_factor` = 3.0.
   - This applies out to `inflation_radius` = 0.45 m.
   - Cells within the inscribed radius are 253.

The **footprint** is a polygon from the URDF: [[0.17, ±0.19], [−0.30, ±0.19]] m around the axle centre.

**Planner: NavFn with A\*.** Finds the cheapest path through the global
costmap, where cost = distance + cell costs. A* uses straight-line distance to the goal as a
heuristic, so it explores fewer cells than Dijkstra for the same path.

**Controller: Regulated Pure Pursuit (RPP).** Picks a "carrot" point on the
path one lookahead distance **L** ahead (0.3–0.9 m). If the carrot is at
(x, y) in the robot's frame, the arc through it has curvature
**κ = 2y / L²**, and the angular speed is **ω = v · κ**. RPP also:
- slows down on tight curves and near the goal
- turns in place first if the path points more than 45° away
- stops if the next second of motion would hit a lethal cell

**BT navigator** runs a Behavior Tree, `navigate_with_proximity_guard.xml`:
1. Replan at 1 Hz.
2. Follow the path, guarded by `IsObstacleTooClose` ([4.6](#46-the-custom-behavior-tree-condition)).
3. If planning or following fails, run recoveries in turn: clear costmaps, spin 90°, wait 5 s, back up 0.3 m. Up to 6 tries.

### 4.6 The custom Behavior Tree condition

`navigation::IsObstacleTooClose` (`src/navigation/src/is_obstacle_too_close.cpp`)
is a `BT::ConditionNode`. It returns SUCCESS when the closest valid LiDAR return within
±30° of straight ahead is nearer than `min_distance` (0.40 m).

- **Hysteresis:** once tripped, it stays tripped until the obstacle is beyond
  `clear_distance` (0.50 m), like a thermostat. With one threshold, sensor noise around
  0.40 m would flip the answer from scan to scan.
- **First tick:** it waits up to 0.25 s for a scan, so it never reports "clear" without having looked.

- **Getting scans:** it takes bt_navigator's `rclcpp::Node` from the
  blackboard and subscribes in its own callback group. Each `tick()` calls
  `spin_some()` on that group (the same pattern as Nav2's `IsBatteryLow`).
- **Plugin loading:** it's compiled as `libis_obstacle_too_close_bt_node.so` with
  `BT_PLUGIN_EXPORT`, so `BT_REGISTER_NODES` exports the
  `BT_RegisterNodesFromPlugin` function. bt_navigator opens every library listed in
  `plugin_lib_names` and calls that function.

**How it's wired into the tree:**

```xml
<RecoveryNode number_of_retries="3" name="FollowPathWithProximityGuard">
  <ReactiveSequence name="GuardedFollowPath">
    <Inverter><IsObstacleTooClose min_distance="0.40" clear_distance="0.50"/></Inverter>
    <RecoveryNode name="FollowPath"> <FollowPath .../> ... </RecoveryNode>
  </ReactiveSequence>
  <ReactiveFallback name="ProximityRecovery">
    <GoalUpdated/>
    <Sequence> <ClearEntireCostmap local/> <BackUp 0.20 m/> </Sequence>
  </ReactiveFallback>
</RecoveryNode>
```

- A **ReactiveSequence** re-checks every child on *every* tick, so the guard is
  evaluated even while FollowPath is running. When an obstacle comes too close,
  the Inverter fails, FollowPath is halted (the controller stops the robot) and the
  RecoveryNode runs the recovery branch.
- The recovery is a **ReactiveFallback**, so a new goal (`GoalUpdated`) interrupts the back-up.
- Each reactive node has only **one** child that can return RUNNING. BehaviorTree.CPP
  can reject reactive nodes whose children take turns returning RUNNING.

`bt_plugins.xml` describes the node for Groot2.

### 4.7 The safety layer

Nothing in Nav2 drives the wheels directly. Every command passes through two more nodes:

`controller / behaviours → /cmd_vel_nav → velocity_smoother → /cmd_vel_smoothed → collision_monitor → /cmd_vel`

- **`velocity_smoother`** limits acceleration (1.0 m/s² speeding up, 1.5 m/s² braking), so speed ramps instead of jumping.
- **`collision_monitor`** reads `/scan` and `/camera/obstacles_filtered` directly, not the
  costmaps. It still works if the planner, costmap or behaviour tree is wrong. Its rules:

| Zone | Where | Effect |
|---|---|---|
| `FrontSlowdown` | up to 0.45 m off the bumper | half speed |
| `DirectionalStop` | 0.25 m off the bumper when driving forward; 0.15 m behind when reversing | stop |
| `FootprintApproach` | the robot's footprint moved along the current command | slow down so a collision is always ≥ 1 s away |
| `source_timeout` | – | stop if a sensor is silent for more than 1 s |

- **Why the stop zone depends on direction:** an ordinary stop zone blocks *all* motion, so a
  robot that stopped in front of a wall could never back away from it.
- **Why 0.25 m:** the camera sees nothing closer than 0.3 m ([6.8](#68-the-safety-layer-drove-into-the-wall-and-then-the-table)).

### 4.8 The patrol manager

`autonomy::MissionManagerNode` (`src/autonomy/src/mission_manager_node.cpp`)
is an `rclcpp_action` client for Nav2's `navigate_to_pose`.

- **Waypoints** come from one flat parameter, `[x1, y1, yaw1, x2, …]`, because ROS 2
  parameters can't hold lists of lists. Each yaw becomes a quaternion:
  a rotation of θ about z is **(x, y, z, w) = (0, 0, sin(θ/2), cos(θ/2))**.
- **Asynchronous:** a 1 Hz timer checks whether the action server is up, so the
  constructor never blocks. That matters inside a component container. Goals go out with
  `async_send_goal`, and three callbacks handle the rest:
  - goal accepted or rejected
  - feedback: logs distance remaining, number of recoveries and elapsed time, throttled
  - result

**State machine on each result:**

| Result | Action |
|---|---|
| SUCCEEDED | next waypoint |
| ABORTED, and the global costmap shows an obstacle within `occupied_radius` (0.30 m) of the waypoint | skip it at once |
| ABORTED otherwise | wait `retry_delay` (1 s) and retry the same waypoint, up to `max_retries`, then skip it |
| Rejected, or the action server is gone | Nav2 is not ready: keep trying, without using up retries |
| CANCELED by someone else | pause the patrol (don't fight the operator) |
| End of the list | start again if `loop`, until `max_loops` (0 = forever) |

The costmap is checked only *after* a failed attempt. By then the robot has driven up to the
waypoint, so its costmap is fresh; checking earlier could skip a waypoint over an obstacle that has since moved.

**Goals are only ever sent from a timer.** The callbacks schedule the next goal and return.
Sending from inside the goal-response callback deadlocks ([6.9](#69-one-rejected-goal-froze-the-patrol)).

**Clean shutdown:** on Ctrl-C, rclcpp shuts down the context, after which no
message can be sent. So the goal is cancelled from a context **pre-shutdown
callback**, which runs just before that point. A destructor would be too late.

---

## 5. How it was built, milestone by milestone

Each milestone was a feature branch and a PR merged into `main`. Each one was verified in
the headless simulation before merging.

| # | PR | What was built | How it was verified |
|---|---|---|---|
| 1 | #42 | Workspace, five `ament_cmake` packages, C++20 with `-Wall -Wextra -Wpedantic` | Clean build, `compile_commands.json` |
| 2 | #43 | URDF/Xacro: diff drive, LiDAR, depth camera, IMU, Gazebo plugins | RViz, `view_frames` |
| 3 | #44 | World, bridge, `sim.launch.py` | Topic rates: clock 249 Hz, scan 9.9, camera 14.9, odom 27.5, IMU 99 |
| 4 | #45 | Point cloud filter composable node | 14 Hz out, ~560 points, no floor, block and table top kept |
| 5 | #46 | EKF, `headless:=true`, TF bridge removed, IMU noise | 29.7 Hz; single TF tree; square-drive comparison ([4.3](#43-state-estimation-the-ekf)) |
| 6 | #47 | slam_toolbox, saved map, LiDAR min range 0.30 m | Map matches the world; 1.4 mm / 0.2° after a full loop |
| 7 | #48 | Nav2 with dual-sensor VoxelLayer, `robot.launch.py`, RViz config | All nodes active; goals behind the table and block; camera A/B test |
| 8 | #49 | C++ patrol manager | Full lap; blocked-waypoint retry/skip; cancel on Ctrl-C |
| 9 | #50 | `IsObstacleTooClose` BT plugin and custom tree | Plugin loads; guard fires on a sudden obstacle; no false triggers |
| 10 | #51 | GTest + launch_testing, lint fixes | 99 tests, 0 failures |

### After the roadmap: improvements

| PR | What changed | How it was verified |
|---|---|---|
| #53 | Cloud transformed and filtered in one pass | Benchmark: 2.7–4.6 ms → 1.4–2.1 ms per cloud, same output |
| #54 | LiDAR self-filter; LiDAR minimum range back to 0.12 m | Exactly the 118 wheel beams masked; SLAM map clean along the driven route |
| #55 | Velocity smoother and collision monitor | Driven at a wall and at the table top, sensor frozen; patrol lap still 6/6 |
| #56 | Guard hysteresis; waits for the first scan | Unit tests; one trip and one back-up in simulation |
| #57 | Patrol skips occupied waypoints after one attempt | Waypoint 2 blocked: 5 reached, 1 skipped; unblocked: 6/6 |
| #58 | GitHub Actions: build and test every PR | All tests pass in a clean `ros:jazzy` container |
| #59 | Patrol no longer freezes when Nav2 rejects a goal | Regression test; robot restarted mid-patrol: 6/6 |

---

## 6. Problems found and how they were fixed

These are the debugging stories behind the design decisions. Each one was
found by measuring, not guessing.

### 6.1 The filter ran at 1.6 Hz instead of 15 Hz
- **Symptom:** `/camera/obstacles_filtered` arrived at 1.6 Hz, though the camera publishes at 15 Hz.
- **Diagnosis:** a best-effort Python subscriber received the raw cloud at about 13 Hz, so the
  transport was fine and the time was going into processing. `CMakeCache.txt`
  showed an empty `CMAKE_BUILD_TYPE`, which means no optimisation.
- **Fix:** the C++ packages default to `Release`, which gave 14 Hz. Each raw cloud is about 10 MB
  (307,200 points × 32 bytes), and unoptimised code with debug iterators is about 9× slower on it.

### 6.2 The EKF would have trusted "perfect" sensors
- **Symptom:** every covariance in `/odom` and `/imu` was zero.
- **Consequence:** robot_localization treats zero as near-certain. The EKF would follow
  whichever sensor claimed certainty, and the IMU orientation is ground truth.
- **Fix:** add Gaussian IMU noise, so Gazebo reports σ². Then fuse only signals with honest
  covariance, or that don't compete: wheel vx/vy, and gyro yaw rate plus acceleration.

### 6.3 Wheel slip
- **Symptom:** after a commanded square, wheel odometry said "back at the start", but the
  robot was 0.45 m away and turned 42° short.
- **Cause:** the wheels slip during turns in place.
- **Response:** the EKF's gyro input corrects for it. Tuning wheel friction is listed in
  [improvements](#9-areas-for-improvement).

### 6.4 The LiDAR saw the robot's own wheels
- **Symptom:** the first SLAM map had dotted trails along the robot's whole route.
- **Measurement:** 118 beams per scan returned 0.12–0.25 m, at ±103–142°. From the
  front bumper, the laser sees both wheels behind it.
- **Dead end:** slam_toolbox's `min_laser_range` didn't help. It only affects
  rasterising the map image; scan matching uses the scan's own `range_min`.
- **First fix (PR #47):** LiDAR minimum range 0.12 → 0.30 m in the URDF. The self-hits vanished,
  but so did every real obstacle in a 0.30 m ring, which later caused a crash ([6.8](#68-the-safety-layer-drove-into-the-wall-and-then-the-table)).
- **Final fix (PR #54):** mask only the beams that land inside the robot's outline
  ([4.2](#42-perception)), and set the minimum back to 0.12 m.

### 6.5 slam_toolbox stuck in "inactive"
- **Symptom:** standalone `slam.launch.py` worked, but in the full system
  slam_toolbox stayed `inactive`. Then Nav2's planner waited forever for map → odom.
- **Cause:** the launch file activated slam_toolbox by catching its "configured"
  transition event. With about 15 processes starting at once, that event was missed.
- **Fix:** let a Nav2 `lifecycle_manager` drive the transitions with service calls
  (`use_lifecycle_manager: true`), the same way Nav2 starts its own servers.

### 6.6 "The camera isn't marking the table", which was a measurement error
- **First probe:** it counted lethal cells *inside* the table-top rectangle and found none, with or
  without the camera.
- **Closer look:** decoding the 3D voxel grid showed the table's *front edge* marked at
  z 0.24–0.48 m across its full width. The LiDAR's 0.12 m scan plane can't produce that.
  From the robot's viewpoint the camera sees the table's front face, not its interior.
- **Correct metric:** count cells along the front edge between the legs:
  10/40 lethal with the camera, 0/40 without.

### 6.7 The controller's missed 20 Hz loops
- **Symptom:** during the first blocked-waypoint patrol, the controller sometimes ran as slowly as 11 Hz.
- **Re-test:** no missed loops on a single goal, on a full lap, or on a later blocked-waypoint
  patrol, with the CPU about 80% idle.
- **Conclusion:** not reproduced, so nothing was tuned. The cause was never established; other
  load on the machine at the time is possible. If it returns, look at CPU load first.

### 6.8 The safety layer drove into the wall, and then the table
- **Test:** bypass the planner and command 0.3 m/s straight at an obstacle.
- **Wall:** the collision monitor slowed the robot, then logged "continue normal operation" and
  pushed against the wall at full speed. Inside 0.30 m, the LiDAR reported nothing, and
  "nothing seen" looks the same as "nothing there". Fixed by the self-filter and the directional stop zone.
- **Table top:** with a stop line 0.15 m off the bumper, the robot still hit the table. Only the camera
  sees the table top, and its edge passed inside the camera's 0.3 m near limit before reaching
  the line. Fixed by moving the line to 0.25 m.
- **Lesson:** a stop line must be further out than the point where the sensor goes blind.

### 6.9 One rejected goal froze the patrol
- **Symptom:** two patrol nodes left over from testing ignored both SIGINT and SIGTERM.
- **Reproduction:** shut Nav2 down in the middle of a goal. The log stopped right after "goal was
  rejected, retrying". A unit test with a fake action server that rejects goals froze the same way.
- **Cause:** `rclcpp_action` runs the goal-response callback while holding an internal lock. The
  node sent its retry from inside that callback, which needs the same lock, so it waited for itself forever.
- **Fix (PR #59):** schedule every goal on a timer. Rejections also stopped counting as
  failures of the waypoint. The patrol now survives a restart of the whole robot and still reaches 6/6.
- **Lesson:** keep callbacks short, and don't call back into the library that is calling you.

### 6.10 Smaller ones
- `rclcpp::PreShutdownCallbackHandle` lives in the `rclcpp` namespace, not in `rclcpp::Context`.
- `PointCloud2Modifier` pads an xyz point to 16 bytes, not 12, for alignment. A unit
  test's expectation was corrected.
- Repeated `ros2 topic hz` measurements need unbuffered output when piped
  (`PYTHONUNBUFFERED=1`), or the numbers are lost when the command is stopped.

---

## 7. Testing

```bash
colcon test && colcon test-result --verbose
```

| Suite | Type | Tests | Covers |
|---|---|---|---|
| `perception/test/test_pointcloud_filter.cpp` | GTest | 12 | The plan's ground (0.0 m) / obstacle (0.6 m) / ceiling (2.5 m) scenario; height and range boundaries; NaN/inf; centroid merging; floor vs truncation; output layout; empty input; invalid leaf size; limits applied after the transform; voxel-key uniqueness; **the real component end to end** with a static TF |
| `perception/test/test_scan_self_filter.cpp` | GTest | 4 | Wheels masked, obstacles at the same range in front or just beside the wheel kept; infinity untouched; laser heading |
| `navigation/test/test_is_obstacle_too_close.cpp` | GTest | 7 | Arc geometry and invalid readings; hysteresis thresholds; **the `.so` loaded into a BT factory** the way bt_navigator loads it, then ticked against published scans |
| `autonomy/test/test_mission_manager.cpp` | GTest | 7 | Occupied-waypoint check on a hand-made costmap; waypoint parsing; yaw → quaternion (unit length, round trip through atan2) |
| `autonomy/test/test_mission_manager_goals.cpp` | GTest | 1 | The real node against a fake action server: rejected goals are retried, no waypoint is lost, and the node shuts down |
| `autonomy/test/test_navigation_lifecycle.py` | launch_testing | 2 | Starts Nav2 on the saved map with static TFs; asserts map_server, amcl, controller, planner, behaviours, velocity smoother, collision monitor and bt_navigator reach **active (3)**; then asserts every process exits cleanly |
| ament linters | lint | 91 | uncrustify, flake8, pep257, xmllint, lint_cmake, cppcheck |

- **Isolation:** the ROS-using GTests use `ament_add_ros_isolated_gtest`. Each runs on its
  own DDS domain, so it can't see or disturb a robot running on the same machine.
- **cppcheck:** ament skips it on cppcheck 2.x by default, which accounts for the 17 "skipped"
  tests. To run it:
  `AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1 ament_cppcheck src/perception src/navigation src/autonomy`.
  It reports no problems.
- **CI:** `.github/workflows/ci.yml` builds everything and runs these tests in a clean
  `ros:jazzy` container on every PR and on `main`. It takes about 6 minutes.
- **Not automated:** the simulation-level behaviour in section 1 (EKF accuracy,
  SLAM accuracy, the fusion A/B, patrol, the guard, the safety layer) was verified by scripted runs in
  headless Gazebo, not by `colcon test`. See [improvements](#9-areas-for-improvement).

---

## 8. Decisions that differ from the plan

| Topic | Plan | This repo | Why |
|---|---|---|---|
| Package names | `amr_*` | no prefix | Personal choice |
| Low floor blocks | 0.10 m | 0.18 m | The LiDAR scans at 0.12 m |
| Odom child frame / EKF `base_link_frame` | `base_link` | `base_footprint` | `base_link` already has a parent |
| Bridged topics | 7 | + `/joint_states`, − `/tf` | robot_state_publisher needs joint states; the EKF owns odom TF |
| Filter `target_frame` | `base_link` | `base_footprint` | With `base_link` (0.075 m up), `min_z` 0.05 would cut real obstacles below 0.125 m |
| EKF inputs | odom vx, vy, yaw rate; IMU yaw, yaw rate, ax | odom vx, vy; IMU yaw rate, ax | Zero covariance from Gazebo ([6.2](#62-the-ekf-would-have-trusted-perfect-sensors)) |
| LiDAR scan | used directly | through a self-filter | Wheel self-hits ([6.4](#64-the-lidar-saw-the-robots-own-wheels)) |
| Speed commands | controller → `/cmd_vel` | through a velocity smoother and collision monitor | Independent safety layer ([4.7](#47-the-safety-layer)) |
| Global costmap | static + inflation | static + VoxelLayer + inflation | So the planner routes around obstacles the static map can't show (the table top) |
| slam_toolbox activation | launch events | lifecycle_manager | Missed events at full-system start-up ([6.5](#65-slam_toolbox-stuck-in-inactive)) |
| BT guard `min_distance` | 0.35 m | 0.40 m, clears at 0.50 m | Trips before the collision monitor's stop line; hysteresis |
| BT structure | `ReactiveFallback` around the condition | `ReactiveSequence` guard + `ReactiveFallback` recovery | One async child per reactive node ([4.6](#46-the-custom-behavior-tree-condition)) |
| Controller | RPP or DWB | RPP | Simple, predictable; replanning handles avoidance |

---

## 9. Areas for improvement

Roughly in order of value. Improvements already made are in
[section 5](#after-the-roadmap-improvements).

### Sensing
1. **Cover the camera's near field.** The camera sees nothing closer than 0.3 m, so the stop
   line has to sit 0.25 m off the bumper. An overhang that *appears* closer than
   that is invisible to both sensors. A bumper or a time-of-flight sensor would cover it.
2. **Realistic odometry.** Add noise and honest covariance to the wheel odometry, for
   example with a small node that fills in covariance from the wheel model. Then the wheel yaw rate
   can be fused too. Add gyro *bias* to the IMU noise: without bias, the simulated heading
   never drifts the way a real one does.
3. **Reduce wheel slip.** Tune the wheel contact in the URDF (`mu1`/`mu2`, `kp`, `kd`)
   so commanded turns match real turns. Today the robot turns about 12° short per 90° turn in place.

### Navigation and behaviour
4. **Local obstacle avoidance.** RPP follows the path and stops if blocked; avoidance
   comes from replanning at 1 Hz. MPPI or DWB would steer around obstacles directly. Compare
   them on the same goals.
5. **Let the guard see the camera.** `IsObstacleTooClose` reads only the LiDAR. Using the local
   costmap would include overhangs, so the tree would back away from them too, rather than
   relying on the collision monitor to stop the robot.
6. **Localisation start-up.** The AMCL initial pose is hard-coded to the origin. Make it a launch
   argument, or use slam_toolbox's localisation mode with the saved pose graph.

### Performance
7. **Zero-copy camera data.** `ros_gz_bridge` can run as a component, so loading it into
   the perception container would avoid copying each ~10 MB cloud between processes.
8. **Live parameter changes.** The filters read their parameters once. A parameter callback
   would allow tuning while they run.

### Engineering
9. **Simulation-in-the-loop tests.** Turn the scripted acceptance runs (goal behind
   the table, driving at a wall and at the table top, guard trigger, patrol lap) into
   `launch_testing` suites with headless Gazebo, so regressions in behaviour are caught too.
10. **Large files.** The serialised pose graph is 13.6 MB. Use Git LFS, or keep only
    the `.yaml`/`.pgm` map in git.
11. **Forward-compatible CMake.** `ament_target_dependencies` is deprecated after Jazzy.
    Moving to `target_link_libraries` with the packages' exported targets eases a future upgrade.
12. **Mission interface.** Expose the patrol as a service or action (start, pause, resume,
    load route), and publish its status for monitoring.

---

## 10. File map

```
src/
├── description/                 robot model
│   ├── urdf/urdf.xacro          body, wheels, caster
│   ├── urdf/sensors.xacro       LiDAR, camera, IMU (with noise)
│   ├── urdf/gazebo_control.xacro diff-drive + joint-state plugins
│   └── launch/display.launch.py RViz model check
├── bringup/                     simulation and whole-system launch
│   ├── worlds/obstacle_course.sdf
│   ├── config/gz_bridge.yaml
│   ├── launch/sim.launch.py     Gazebo, bridge, robot_state_publisher, EKF, scan self-filter
│   ├── launch/robot.launch.py   everything in one command
│   └── rviz/navigation.rviz
├── perception/
│   ├── src/cloud_filter.cpp     pure filtering maths
│   ├── src/pointcloud_filter_component.cpp
│   ├── src/scan_self_filter.cpp           masks the robot's own wheels
│   ├── src/scan_self_filter_component.cpp
│   ├── config/perception_params.yaml
│   ├── launch/perception.launch.py
│   └── test/test_pointcloud_filter.cpp, test_scan_self_filter.cpp
├── navigation/
│   ├── config/ekf.yaml, mapper_params_online_async.yaml, nav2_params.yaml
│   ├── maps/obstacle_course.{yaml,pgm,posegraph,data}
│   ├── src/is_obstacle_too_close.cpp   BT plugin
│   ├── behavior_trees/navigate_with_proximity_guard.xml
│   ├── bt_plugins.xml                  Groot2 node model
│   ├── launch/slam.launch.py, navigation.launch.py
│   └── test/test_is_obstacle_too_close.cpp
└── autonomy/
    ├── src/mission_manager_node.cpp
    ├── config/patrol_waypoints.yaml
    ├── launch/autonomy.launch.py
    └── test/test_mission_manager.cpp, test_mission_manager_goals.cpp, test_navigation_lifecycle.py
```
