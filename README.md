# TurtleBot3 Autonomous Navigation — Global + Local Planning (MATLAB ↔ ROS2)

A full navigation pipeline for a **TurtleBot3 Waffle Pi**, bridging **MATLAB**
and **ROS2** to plan and execute a path from the robot's live pose to a goal
set interactively in RViz — combining a global sampling-based planner with a
real-time local planner for obstacle avoidance.

## Pipeline overview

1. MATLAB connects to ROS2 as a node, publishing `/cmd_vel` and subscribing
   to `/odom` and `/goal_pose`.
2. Loads the environment's occupancy map and localizes the robot from live
   odometry.
3. **Global planning** — `PRM` or `RRT` computes a path from the robot's
   current pose to the goal over an inflated occupancy map.
4. `optimizePath` smooths the sampled path into something the robot can
   actually track.
5. **Local planning** — a `TEB` (Timed Elastic Band) controller closes the
   loop in real time: reads odometry, computes velocity commands within the
   robot's kinematic limits, and publishes `/cmd_vel` until the goal is
   reached.

## Repo structure

```
matlab/       MATLAB Live Script (navigation pipeline) + helper class
ros2_ws/src/  ROS2 packages: TurtleBot3 nav2 launch files + Gazebo sim world/models
maps/         Environment occupancy grid (.pgm) used for planning
```

## Stack

`ROS2` · `MATLAB ROS Toolbox` · `Nav2` · `Gazebo` · `TurtleBot3 Waffle Pi` ·
PRM / RRT (global planning) · TEB (local planning / obstacle avoidance)

---

## Usage

### 1. Build the workspace
```bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
```

### 2a. Run in simulation (Gazebo)
```bash
ros2 launch turtlebot3_gazebo <your_world>.launch.py
```
This spawns the robot in a simulated version of the environment — good for
testing the MATLAB pipeline before touching a real robot.

### 2b. Run on a real TurtleBot3 (via SSH)

**On the robot itself** (SSH into its onboard Raspberry Pi):
```bash
ssh <user>@<robot_ip>
source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=<matching_id>          # must match your PC's domain ID
ros2 launch turtlebot3_bringup robot.launch.py
```

**On your PC** (same network, same `ROS_DOMAIN_ID`):
```bash
source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=<matching_id>
ros2 launch turtlebot3_navigation2 <your_bringup_launch>.launch.py use_sim_time:=False
```

> ⚠️ Use the **full Nav2 bringup** (not a stripped-down/no-localization
> variant) if your pipeline needs the `map → odom` TF — that transform is
> only published once AMCL/localization is actually running. A no-nav
> bringup will leave goal-frame transforms failing.

### 3. Run the MATLAB pipeline
Open and run the `.mlx` file in `matlab/` in MATLAB, with the ROS Toolbox,
on the same `ROS_DOMAIN_ID` as the robot.

### 4. Send a goal
In RViz, use **2D Goal Pose** to click a target on the map. The pipeline
will plan a global path, optimize it, and drive the robot there while
avoiding obstacles.

---

## Notes / lessons learned

- `ROS_DOMAIN_ID` must match on every machine (robot + PC) — mismatches
  cause "nodes exist but nothing can see them" style bugs that look like
  connection issues but aren't.
- Map inflation before planning is required so the *planned path* (a point)
  still leaves clearance for the robot's real physical footprint.
- `map → odom` TF requires localization (AMCL) to be running — if you're
  only bringing up base drivers without the nav stack, transforms into
  `map` will fail even though everything else looks connected.
