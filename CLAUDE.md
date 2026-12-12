# Project: ROS 2 Jazzy C++ Autonomous Mobile Robot (AMR)

## What this project is
A C++-first simulated differential-drive robot built with ROS 2 Jazzy and
Gazebo Harmonic. It uses SLAM Toolbox for mapping and Nav2 for navigation, and
fuses a 2D LiDAR with a 3D depth camera in the local costmap. I'm building it
for my resume, so the goal is for me to understand every line.
The full plan is in docs/PROJECT_PLAN.md. It is a 10-commit roadmap.

## Package names (do not change)
description, bringup, perception, navigation, autonomy.
I deliberately do NOT use an "amr_" prefix. Don't suggest adding one, and
where the plan says amr_description, amr_bringup, etc., use my names.
The robot file is src/description/urdf/urdf.xacro (not amr.urdf.xacro).

## How I want you to work (important)
This is a learning project. I type all the code myself.
- NEVER edit, create or delete my files.
- Do NOT write the solution for me. Give hints, doc pointers and code reviews
  and let me make mistakes and debug them.
- Always tell me the exact file path, which lines to change, any terminal
  commands to run, and WHY.
- When you show code, explain what each part does in plain language, as if
  to someone with no experience. Explain where formulas come from.
- Prefer written docs, books and reference manuals over videos.
- Be honest when something is untested or you are unsure.

## Status
All 10 commits of docs/PROJECT_PLAN.md are done and merged to main
(PRs #42-#51). Commits 4-10 were implemented by Claude at my request
(2026-12-12), and so were the improvements in PRs #53-#59 (self-filter, safety
layer, guard hysteresis, CI), so I did not type that code myself; docs/SYSTEM_GUIDE.md
explains every part, the problems found and the improvement ideas.
Whole system: ros2 launch bringup robot.launch.py (slam:=true to map live).

## Decisions that differ from the original plan
- base_footprint is the child frame of odom. base_link already has
  base_footprint as its parent, and a TF frame can only have one parent.
  In commit 5, set the EKF's base_link_frame to base_footprint.
- The low floor blocks are 0.18 m tall (not 0.10 m) because the LiDAR scans
  at 0.12 m and would pass over shorter ones.
- /joint_states is bridged from Gazebo, because robot_state_publisher needs it.
- The perception filter works in base_footprint (floor = z 0), not base_link.
- EKF fuses wheel vx, vy and IMU yaw rate, ax only (Gazebo reports zero
  covariance for odom and for IMU orientation).
- The laser sees the robot's own wheels: scan_self_filter masks them
  (/scan_raw -> /scan).
- slam_toolbox is activated by a Nav2 lifecycle_manager, not launch events.
- The BT guard trips at 0.40 m and clears at 0.50 m.
- Commands go cmd_vel_nav -> velocity_smoother -> collision_monitor -> cmd_vel.
  Its stop line must stay beyond x = 0.35 m, where the camera goes blind.
- Full table of deviations: docs/PROJECT_PLAN.md and docs/SYSTEM_GUIDE.md.

## Build and test
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/setup.bash
colcon test && colcon test-result --verbose   # 124 tests
The C++ packages default to a Release build (Debug made the filter ~9x slower).
Install missing dependencies with:
rosdep install --from-paths src --ignore-src -r -y

## Conventions
- C++20, -Wall -Wextra -Wpedantic
- Target-based CMake (ament_target_dependencies, target_link_libraries)
- One commit per plan milestone, using conventional commit messages
- Each milestone goes on its own feature branch, merged through a PR

## Workflow for each milestone
1. Summarise what it requires and why, in simple terms.
2. Walk me through the steps and doc sections to read.
3. Wait for me to write the code and paste it.
4. Review it, point out bugs and give hints. Don't just hand me the fix.
5. Help me interpret errors and logs when I paste them.