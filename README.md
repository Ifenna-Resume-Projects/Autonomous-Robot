# Autonomous Mobile Robot: ROS 2 Jazzy, C++, Gazebo Harmonic, Nav2

A simulated differential-drive robot that maps a room, localises, and patrols
autonomously while avoiding obstacles that no single sensor can see on its
own. A 2D LiDAR catches low blocks; a tilted depth camera catches a table top
that the LiDAR passes underneath. Both are fused into Nav2's 3D voxel costmap.

The core logic is custom C++:
- **Point cloud filter** (`perception`): a composable node that transforms the
  depth cloud into a floor-level frame, strips the floor and ceiling, and
  voxel-downsamples about 300k points to about 560 at camera rate.
- **LiDAR self-filter** (`perception`): masks the beams that hit the robot's own
  wheels, so close obstacles stay visible.
- **Proximity guard** (`navigation`): a Nav2 Behavior Tree plugin that halts
  path following and backs away when something appears right in front of the robot.
- **Patrol manager** (`autonomy`): a `NavigateToPose` action client with
  retry/skip logic and a clean cancel on shutdown.

Every speed command also passes through a velocity smoother and a collision monitor
that reads the sensors directly and stops the robot if one goes silent.

Robot model, world, EKF, slam_toolbox and Nav2 are configured to match.

**Full documentation:** [docs/SYSTEM_GUIDE.md](docs/SYSTEM_GUIDE.md) covers how
the system works, how it was built, the problems found and fixed, testing, and
areas for improvement.
The roadmap is in [docs/PROJECT_PLAN.md](docs/PROJECT_PLAN.md).

## Results (headless simulation)

| | |
|---|---|
| EKF (wheels + gyro) vs wheel odometry after a 1 m square | 3 mm / 0.1° vs 0.45 m / 42° from ground truth |
| SLAM after a full loop of the room | 1.4 mm / 0.2° from ground truth |
| Table edge in the costmap, LiDAR + camera vs LiDAR only | 10/40 vs 0/40 cells marked |
| Patrol lap, blocked waypoint, Ctrl-C | 6/6 reached; occupied waypoint skipped; goal cancelled in 20 ms |
| Commanded straight at the table top, bypassing the planner | stopped 0.24 m away, 3 of 3 runs |
| `colcon test`, locally and in CI | 124 tests, 0 failures |

## Quick start

Requirements: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic (`ros-jazzy-ros-gz`),
Nav2, slam_toolbox, robot_localization.

```bash
git clone https://github.com/Ifenna-Resume-Projects/Autonomous-Robot.git
cd Autonomous-Robot
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/setup.bash

ros2 launch bringup robot.launch.py            # sim + EKF + perception + Nav2 + RViz
ros2 launch autonomy autonomy.launch.py        # in a second terminal: start patrolling
```

Options: `slam:=true` maps live instead of using the saved map;
`headless:=true rviz:=false` runs with no windows.

Tests: `colcon test && colcon test-result --verbose`

## Packages

| Package | Contents |
|---|---|
| `description` | URDF/Xacro robot: diff drive, 2D LiDAR, RGB-D camera, IMU, Gazebo plugins |
| `bringup` | Obstacle-course world, ros_gz bridge, simulation and whole-system launch files, RViz config |
| `perception` | C++ PointCloud2 obstacle filter and LiDAR self-filter (composable nodes) |
| `navigation` | EKF, slam_toolbox and Nav2 configs, saved map, C++ BT plugin and custom behaviour tree |
| `autonomy` | C++ patrol manager; unit and launch_testing integration tests |
