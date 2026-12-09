# Differential Drive Lidar Camera Development Logs

What is going on here is that I want to describe the robot's parts, where they are, how they move and what they sense. The reasoning behind that is that RViz, TF, Gazebo, SLAM and NAV2 all depend on this description

## The Main Ideas

- **Link:** a rigid part.
- **Joint:** how a child attaches to its parent. `fixed` never moves; `continuous` spins.
- **Xacro:** URDF with variables and reusable macros.
- **Axes:** x forward, y left, z up, in meters and radians.