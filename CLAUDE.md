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
Done and merged to main:
- Commit 1: workspace and 5 package skeletons
- Commit 2: differential-drive URDF/Xacro with LiDAR, depth camera, IMU,
  Gazebo sensor blocks and the diff-drive plugin; display.launch.py and RViz
  verified, with an unbroken TF tree

In progress:
- Commit 3 (branch feat/bringup-gazebo-sim): obstacle_course.sdf,
  gz_bridge.yaml, sim.launch.py. Verified: robot spawns, all bridged topics
  publish at expected rates, use_sim_time set, TF tree unbroken, scan and
  point cloud align with Gazebo geometry in RViz. PR open, awaiting merge.

Still to do: commits 4-10 in docs/PROJECT_PLAN.md (PointCloud2 filter
composable node, EKF, slam_toolbox, Nav2 with a 2D + 3D costmap, C++ patrol
manager, custom Behavior Tree condition node, tests).

## Decisions that differ from the original plan
- base_footprint is the child frame of odom. base_link already has
  base_footprint as its parent, and a TF frame can only have one parent.
  In commit 5, set the EKF's base_link_frame to base_footprint.
- The low floor blocks are 0.18 m tall (not 0.10 m) because the LiDAR scans
  at 0.12 m and would pass over shorter ones.
- /joint_states is bridged from Gazebo, because robot_state_publisher needs it.
- Known issues to check: the 360-degree LiDAR is partly blocked by the robot's
  own body, and the camera point cloud frame may need correcting.

## Build and test
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/setup.bash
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