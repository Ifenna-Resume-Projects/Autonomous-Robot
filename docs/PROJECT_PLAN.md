# Project Plan: ROS 2 Jazzy C++ Autonomous Mobile Robot

> Package names in this repo: `description`, `bringup`, `perception`,
> `navigation`, `autonomy` (no `amr_` prefix). Robot model:
> `src/description/urdf/urdf.xacro`. See CLAUDE.md for working rules.

## Goal
A C++-first differential-drive AMR in ROS 2 Jazzy + Gazebo Harmonic, using
SLAM Toolbox for 2D mapping and Nav2 for planning, with a local costmap that
fuses a 2D LiDAR and a 3D depth camera. Custom C++ is written for perception
(composable node), mission control (action client) and a Nav2 BT plugin,
rather than relying only on YAML and stock launch files.

## Status
- [x] Commit 1: workspace and package skeletons
- [x] Commit 2: URDF/Xacro with sensors
- [x] Commit 3: Gazebo world + bridge + sim launch (PR #44)
- [x] Commit 4: PointCloud2 filter composable node (PR #45)
- [x] Commit 5: EKF (wheel odom + IMU) (PR #46)
- [x] Commit 6: slam_toolbox (PR #47)
- [x] Commit 7: Nav2 with 2D + 3D local costmap (PR #48)
- [x] Commit 8: C++ patrol manager (NavigateToPose client) (PR #49)
- [x] Commit 9: custom BT condition node (PR #50)
- [x] Commit 10: GTest + launch_testing (PR #51)

How each milestone was built and verified, and what to improve next, is in
[SYSTEM_GUIDE.md](SYSTEM_GUIDE.md). PRs #53-#59 then added improvements beyond
this plan; they are listed in the guide's section 5.

## Decisions that differ from the original plan
| Topic | Original plan | This repo | Why |
|---|---|---|---|
| Package names | `amr_*` | no prefix | Personal choice |
| Robot file | `amr.urdf.xacro` | `urdf.xacro` | Personal choice |
| Low floor blocks | 0.10 m tall | 0.18 m tall | LiDAR scans at 0.12 m and would pass over 0.10 m blocks |
| Bridged topics | 7 topics | + `/joint_states` | robot_state_publisher needs joint states for wheel TFs |
| Odom child frame | `base_link` | `base_footprint` | `base_link` already has `base_footprint` as parent; a TF frame can have only one parent |
| EKF `base_link_frame` (commit 5) | `base_link` | `base_footprint` | Same reason as above |
| `/tf` bridge (commit 5) | bridged | not bridged | The EKF is the only publisher of odom -> base_footprint |
| Filter `target_frame` (commit 4) | `base_link` | `base_footprint` | `base_link` is 0.075 m up, so `min_z` 0.05 there would cut obstacles below 0.125 m |
| EKF inputs (commit 5) | odom vx, vy, yaw rate; IMU yaw, yaw rate, ax | odom vx, vy; IMU yaw rate, ax | Gazebo reports zero covariance: IMU yaw is ground truth, and odom yaw rate would drown out the gyro |
| LiDAR scan (commit 6, PR #54) | used directly | through a self-filter node | The laser saw the robot's own wheels (up to 0.25 m away) and SLAM mapped them |
| Speed commands (PR #55) | controller -> `/cmd_vel` | through velocity_smoother and collision_monitor | Independent safety layer |
| Global costmap (commit 7) | static + inflation | static + VoxelLayer + inflation | Lets the planner route around obstacles not in the static map (the table top) |
| slam_toolbox activation (commit 7) | launch events | Nav2 lifecycle_manager | The activate event was missed at full-system start-up |
| BT guard `min_distance` (commit 9) | 0.35 m | 0.40 m, clears at 0.50 m | Trips before the collision monitor's stop line; hysteresis stops flicker |

Known issues from commit 2, both resolved: the LiDAR self-hits (fixed by
the scan self-filter) and the camera point cloud frame (`camera_link` with
`gz_frame_id`, verified in commits 3 and 4).

---

## 1. System architecture

- **Simulator (ros_gz + Gazebo Harmonic):** diff-drive robot with 2D LiDAR
  (`/scan`), RGB-D camera (`/camera/points`), wheel odometry (`/odom`) and
  IMU (`/imu`).
- **Perception (`pointcloud_filter_component`, C++):** transforms the camera
  cloud into `base_link`, removes floor/ceiling/out-of-range points,
  voxel-downsamples, publishes `/camera/obstacles_filtered`.
- **TF2 & state estimation:** robot_state_publisher for static sensor
  extrinsics; robot_localization EKF fuses odom + IMU into `odom -> base_footprint`.
- **SLAM (slam_toolbox):** consumes `/scan` and odom TF, publishes `/map`
  and `map -> odom`.
- **Navigation (Nav2):**
  - Global costmap: static map layer + inflation.
  - Local costmap: VoxelLayer fusing `/scan` (low obstacles, walls) and
    `/camera/obstacles_filtered` (tables, overhangs, tall obstacles).
- **Mission executive (`mission_manager_node`, C++):** NavigateToPose action
  client that patrols waypoints with retry/skip logic, plus a custom BT
  condition node.

## 2. Documentation roadmap

| Subsystem | Read | Focus on |
|---|---|---|
| CMake / ament_cmake | ament_cmake user docs; Creating a package | `find_package`, `ament_target_dependencies`, `target_link_libraries`, `target_include_directories`, `install(TARGETS ...)`, `ament_package()` |
| colcon | Using colcon to build packages; CMake buildsystem guide | `--symlink-install`, `-DCMAKE_EXPORT_COMPILE_COMMANDS=ON`, out-of-source builds |
| Composition | Writing a Composable Node (C++); Composition concepts | `rclcpp_components`, `RCLCPP_COMPONENTS_REGISTER_NODE`, intra-process comms |
| URDF & TF2 | Using URDF with robot_state_publisher; tf2 tutorials | xacro macros, Gazebo sensor plugins, `tf2_ros::Buffer` / `TransformListener` |
| Gazebo bridge | ros_gz docs; ros_gz_bridge parameter bridge | `ros_gz_sim`, `parameter_bridge`, gz.msgs ↔ ROS msg mapping |
| SLAM | Nav2 "Navigating while Mapping" | `online_async_launch.py`, frames, `scan_topic`, pose-graph serialization |
| Costmaps | Nav2 Voxel Layer parameters | `observation_sources`, min/max obstacle height, marking, clearing |
| Actions & BT | Writing an action server and client (C++); Writing a new BT plugin | `rclcpp_action::Client<NavigateToPose>`, custom BT nodes |

## 3. Build-system conventions
- `CMAKE_CXX_STANDARD 20`, `CMAKE_CXX_STANDARD_REQUIRED ON`,
  `add_compile_options(-Wall -Wextra -Wpedantic)`.
- Target-based linking only: no global `include_directories()` / `link_directories()`.
- Composable nodes are `SHARED` libraries registered with
  `rclcpp_components_register_nodes()`.
- Explicitly `install()` headers, libraries, executables, and
  launch/config/world directories before `ament_package()`.
- Dev build:
  `colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON`

---

## 4. Commit-by-commit plan

### Phase 1: Workspace, robot model and simulation

#### Commit 1: `chore: initialize colcon workspace and C++ package skeleton` ✅
- Root `.gitignore` (build/, install/, log/, .vscode/), README, five
  `ament_cmake` packages with their directories.
- Core deps in package.xml: rclcpp, rclcpp_components, sensor_msgs,
  geometry_msgs, nav_msgs, tf2, tf2_ros.
- **Accept:** colcon build exits 0 with zero warnings; `compile_commands.json` generated.

#### Commit 2: `feat(description): add differential-drive URDF/Xacro with 2D LiDAR and 3D depth camera` ✅
- `description/urdf/urdf.xacro` (+ macro/sensor/gazebo xacro files),
  `launch/display.launch.py`, `rviz/urdf_check.rviz`.
- `base_footprint` at z = 0, fixed joint to `base_link`; two drive wheels;
  passive caster.
- LiDAR `laser_link` ~0.12 m high, 360°, 720 samples, 0.12–12.0 m.
- RGB-D camera ~0.45 m high on a mast, pitched down ~0.10 rad, 87° HFOV,
  0.3–5.0 m; optical frame `camera_depth_optical_frame` (-90° roll, -90° yaw).
- Gazebo `gpu_lidar`, `rgbd_camera`, `imu` sensors and diff-drive plugin.
- **Accept:** xacro expands cleanly; RViz shows the robot; `view_frames`
  shows an unbroken tree to `laser_link` and `camera_depth_optical_frame`.

#### Commit 3: `feat(bringup): launch Gazebo Harmonic world and ros_gz_bridge` ✅
- `bringup/worlds/obstacle_course.sdf`: enclosed walls, low floor blocks
  (0.18 m, LiDAR-only), table/bridge overhangs with 0.35 m clearance
  (camera-only).
- `bringup/config/gz_bridge.yaml`, `bringup/launch/sim.launch.py`.
- Bridge:
  - `/clock` (gz → ROS)
  - `/cmd_vel` (ROS → gz)
  - `/odom` (gz → ROS)
  - `/tf` (gz → ROS)
  - `/scan` (gz → ROS)
  - `/camera/points` (gz → ROS)
  - `/imu` (gz → ROS)
  - `/joint_states` (gz → ROS)
- `use_sim_time: true` on robot_state_publisher and all downstream nodes.
- **Accept:** robot spawns cleanly; teleop updates `/odom`, `/scan`,
  `/camera/points` at expected rates (`ros2 topic hz`); scan and cloud align
  with Gazebo geometry in RViz.

### Phase 2: C++ perception and state estimation

#### Commit 4: `feat(perception): implement C++ PointCloud2 obstacle filter composable node`
- `perception/include/perception/pointcloud_filter_component.hpp`,
  `src/pointcloud_filter_component.cpp`, `config/perception_params.yaml`,
  `launch/perception.launch.py`.
- Class `perception::PointCloudFilterComponent : rclcpp::Node`, constructor
  `explicit PointCloudFilterComponent(const rclcpp::NodeOptions & options)`.
- Parameters: `target_frame: base_link`, `min_z: 0.05`, `max_z: 1.80`,
  `min_range: 0.25`, `max_range: 4.0`, `voxel_leaf_size: 0.04`.
- Callback: TF lookup (try/catch `tf2::TransformException`) → transform to
  `base_link` → height/range filter → voxel downsample → publish
  `/camera/obstacles_filtered` with `SensorDataQoS`.
- SHARED library + `rclcpp_components_register_nodes`; run in
  `component_container_mt` with `use_intra_process_comms: true`.
- **Accept:** `ros2 component list` shows the node; floor fully removed,
  table edges and overhangs kept.

#### Commit 5: `feat(localization): add EKF sensor fusion for wheel odometry and IMU`
- `navigation/config/ekf.yaml`, update `bringup/launch/sim.launch.py`.
- ekf_node at 30 Hz, `two_d_mode: true`, `odom_frame: odom`,
  `base_link_frame: base_footprint`, `world_frame: odom`, `publish_tf: true`.
- Stop the diff-drive plugin/bridge publishing odom TF so the EKF is the only
  broadcaster.
- `odom0: /odom` (vx, vy, yaw rate); `imu0: /imu` (yaw, yaw rate, ax,
  `imu0_remove_gravitational_acceleration: true`).
- **Accept:** `/odometry/filtered` at 30 Hz; `view_frames` shows ekf_node as
  sole odom publisher, no TF conflicts.

### Phase 3: SLAM and multi-sensor Nav2

#### Commit 6: `feat(navigation): integrate slam_toolbox for online asynchronous mapping`
- `navigation/config/mapper_params_online_async.yaml`,
  `launch/slam.launch.py`, saved maps in `navigation/maps/`.
- `odom_frame: odom`, `map_frame: map`, `base_frame:` (decide: `base_link`
  or `base_footprint`, keep consistent with EKF), `scan_topic: /scan`,
  `mode: mapping`, `resolution: 0.05`, `max_laser_range: 12.0`,
  `use_sim_time: true`.
- Loop closure: `do_loop_closing: true`, `loop_search_maximum_distance: 3.0`,
  `minimum_travel_distance: 0.25`, `minimum_travel_heading: 0.25`.
- Clean lifecycle activation in the launch file.
- **Accept:** drift-free `/map` and `map -> odom`; `save_map` and
  `serialize_map` write to `navigation/maps/`.

#### Commit 7: `feat(navigation): configure Nav2 with 2D LiDAR + 3D PointCloud2 local costmap`
- `navigation/config/nav2_params.yaml`, `launch/navigation.launch.py`
  (`slam:=True/False` for SLAM vs AMCL).
- controller_server (RPP or DWB), planner_server (NavFn or Smac2D),
  behavior_server, bt_navigator, lifecycle_manager.
- Local VoxelLayer: `z_voxels: 16`, `z_resolution: 0.12`, `origin_z: 0.0`,
  `mark_threshold: 0`, `observation_sources: scan points`.
  - `scan`: `/scan`, LaserScan, height 0.05–0.30, obstacle range 3.5,
    raytrace 4.0, mark + clear.
  - `points`: `/camera/obstacles_filtered`, PointCloud2, height 0.30–1.80,
    obstacle range 3.0, raytrace 3.5, mark + clear.
- Footprint/robot_radius; inflation `inflation_radius: 0.45`,
  `cost_scaling_factor: 3.0`.
- **Accept:** a goal behind both a low block and a table is reached by routing
  around both.

### Phase 4: C++ autonomy and custom Nav2 plugins

#### Commit 8: `feat(autonomy): build C++ NavigateToPose action client patrol manager`
- `autonomy/include/autonomy/mission_manager_node.hpp`,
  `src/mission_manager_node.cpp`, `config/patrol_waypoints.yaml`,
  `launch/autonomy.launch.py`.
- `rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>`;
  waypoints `[x, y, yaw]` from parameters; yaw → quaternion via `tf2::Quaternion`.
- `wait_for_action_server`, `async_send_goal` with goal-response, feedback
  (throttled `distance_remaining`, `number_of_recoveries`) and result callbacks.
- Retry ABORTED goals up to `max_retries`, then skip; cancel all goals on SIGINT.
- **Accept:** full patrol loop runs; blocked waypoints are retried or
  skipped; clean shutdown.

#### Commit 9: `feat(navigation): write custom C++ Nav2 Behavior Tree condition node`
- `navigation/include/navigation/is_obstacle_too_close.hpp`,
  `src/is_obstacle_too_close.cpp`, `bt_plugins.xml`,
  `behavior_trees/navigate_with_proximity_guard.xml`.
- `IsObstacleTooClose : BT::ConditionNode`, ports `min_distance` (0.35) and
  `scan_topic` (`/scan`); uses the blackboard's `node`; SUCCESS when the
  forward arc is closer than `min_distance`.
- `BT_REGISTER_NODES`, SHARED lib with `BT_PLUGIN_EXPORT`; add to
  `plugin_lib_names`; use inside a ReactiveFallback to trigger backup/clear.
- **Accept:** plugin loads without errors; a suddenly spawned obstacle
  triggers the recovery subtree.

#### Commit 10: `test(autonomy): add C++ GTest unit tests and launch_testing integration test`
- `perception/test/test_pointcloud_filter.cpp` (GTest),
  `autonomy/test/test_navigation_lifecycle.py` (launch_testing).
- Synthetic clouds with ground (z = 0.0), obstacle (z = 0.6) and ceiling
  (z = 2.5) points; assert exact counts and bounds.
- Launch test checks `/bt_navigator/get_state` reaches active (id 3).
- **Accept:** `colcon test --packages-select perception autonomy` and
  `colcon test-result --verbose` pass 100%, no hangs or leaks.