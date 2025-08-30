# DWA Local Planner for ROS2 (Humble)

## Project Overview
This project implements a modular, minimal, and robust Dynamic Window Approach (DWA) local planner for TurtleBot3 and other differential-drive robots in ROS2 Humble. The planner is designed for clarity, maintainability, and extensibility, and is fully compatible with Gazebo simulation and the standard ROS2 navigation stack.

**Dynamic Window Approach (DWA)** is a real-time collision avoidance and local path planning algorithm. It samples possible velocity commands, simulates their resulting trajectories, evaluates them using cost functions, and selects the best command to safely and efficiently reach the goal.

---

## Architecture

```
+-------------------+
|   dwa_node.py     |  <--- Main ROS2 Node: handles topics, state, and coordination
+-------------------+
         |
         v
+-------------------+
|   dwa_planner.py  |  <--- DWA algorithm: samples, simulates, evaluates, selects
+-------------------+
         |
   +-----+-----+
   |           |
   v           v
trajectory.py  evaluator.py
 (simulate)     (costs)
         |
         v
+-------------------+
|  visualizer.py    |  <--- Publishes RViz markers for best/candidate trajs, goal, obstacles
+-------------------+
```

---

## Module Descriptions

- **dwa_node.py**: Main ROS2 node. Handles subscriptions (odometry, scan, goal), publishes velocity commands, manages state, and coordinates the planner and visualizer.
- **dwa_planner.py**: Core DWA logic. Samples velocity commands, simulates trajectories, evaluates costs, and selects the best command.
- **trajectory.py**: Simulates robot motion using a unicycle model for each (v, w) command.
- **evaluator.py**: Computes cost functions (heading, clearance, smoothness, etc.) for each trajectory.
- **visualizer.py**: Publishes best trajectory, candidate trajectories, goal, and obstacles as RViz markers.

---

## Parameter Documentation
All parameters are set in `config/dwa_params.yaml`. Key parameters include:

| Parameter           | Description                                      | Typical Value |
|---------------------|--------------------------------------------------|--------------|
| min_v, max_v        | Linear velocity limits (m/s)                     | 0.0, 0.22    |
| min_w, max_w        | Angular velocity limits (rad/s)                  | -2.84, 2.84  |
| acc_lin, acc_rot    | Linear/angular acceleration limits               | 0.5, 1.0     |
| num_v_samples       | Number of linear velocity samples                | 8            |
| num_w_samples       | Number of angular velocity samples               | 8            |
| dt                  | Time step for simulation (s)                     | 0.1          |
| predict_time        | Trajectory prediction horizon (s)                | 2.0          |
| goal_tolerance      | Distance to consider goal reached (m)            | 0.1          |
| orient_tolerance    | Orientation tolerance at goal (rad)              | 0.2          |
| stop_clearance      | Min distance to obstacles for stopping (m)       | 0.2          |
| heading_weight      | Cost weight for heading to goal                  | 1.0          |
| clearance_weight    | Cost weight for obstacle clearance               | 1.5          |
| smoothness_weight   | Cost weight for smoothness                       | 0.1          |
| velocity_weight     | Cost weight for forward velocity                 | 0.2          |
| collision_penalty   | Penalty for collision trajectories               | 1e6          |
| frame_id            | Reference frame for visualization                | map          |
| candidate_lifetime  | Lifetime of candidate trajectory markers (s)     | 0.5          |
| best_lifetime       | Lifetime of best trajectory marker (s)           | 0.0          |
| goal_lifetime       | Lifetime of goal marker (s)                      | 0.0          |
| obstacle_radius     | Radius for obstacle visualization (m)            | 0.08         |

---

## How It Works
1. **Receives odometry and laser scan data** from the robot/simulation.
2. **Samples possible (v, w) commands** within dynamic and kinematic limits.
3. **Simulates each command** using the unicycle model to generate a trajectory.
4. **Evaluates each trajectory** using cost functions (heading, clearance, smoothness, etc.).
5. **Selects the best command** (lowest penalty, highest safety/efficiency).
6. **Publishes the velocity command** to `/cmd_vel` and visualizes the result in RViz.
7. **Logs the penalty value** for each planning cycle in the terminal.
8. **Detects goal reached** and stops the robot.

---

## Cloning and Using This Repository

```bash
git clone https://github.com/AbhinashKumar-kota/dwa_local_planner.git
cd dwa_local_planner
# Place this folder inside your ROS2 workspace's src directory, then:
cd ~/ros2_ws
colcon build --packages-select dwa_local_planner
source install/setup.bash
```

---


## Usage

### 1. Build the workspace
```bash
cd ~/ros2_ws
colcon build --packages-select dwa_local_planner
source install/setup.bash
```

### 2. Launch Gazebo simulation (TurtleBot3 example)
```bash
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

### 3. Launch the DWA plannerLaunch RViz
```bash
ros2 launch turtlebot3_navigation2 navigation2.launch.py rviz:=true
```

### 4. Launch the DWA planner
```bash
ros2 launch dwa_local_planner dwa_planner.launch.py
```

### 5. Set the initial pose and navigation goal in RViz
- Use the "2D Pose Estimate" tool to set the robot's initial pose
- Use the "2D Nav Goal" tool to set a navigation goal

---

## Visualization in RViz
- **Best Trajectory**: Red line showing the selected path.
- **Candidate Trajectories**: Colored lines (green to red) showing all sampled options.
- **Goal Marker**: Green sphere at the navigation goal.
- **Obstacles**: Gray spheres at detected obstacle locations.

---

## Logging and Debugging
- **Penalty Value**: Printed in the terminal for each planning cycle.
- **Goal Reached**: Clear message when the robot reaches the goal.
- **Troubleshooting**:
  - If the robot does not move, check `/cmd_vel`, `/odom`, `/scan`, and `/goal_pose` topics.
  - Set the initial pose in RViz before setting a goal.
  - Check for TF errors in RViz and set the fixed frame to `map`.
  - Review terminal logs for warnings or errors.

---

## Testing & Validation
- Tested in Gazebo simulation with TurtleBot3.
- Validated for:
  - Obstacle avoidance
  - Goal reaching
  - Parameter tuning for smooth and safe navigation
- Lint and style checks included in `test/`.

---

## Working Demo

A brief video demonstration of the DWA local planner in action navigating a TurtleBot3 in a Gazebo simulation.

➡️ **[View the Project Demo on Google Drive](https://drive.google.com/file/d/1XP9SwI8va2_KlJVfDkrBGXCYa78-TmEB/view?usp=sharing)**

---

## Resources
For those interested in diving deeper into the concepts behind this planner, these core resources provide a great starting point, from theory to implementation:

- **DWA YouTube Tutorial**: [A Visual Explanation of the Dynamic Window Approach](https://youtu.be/16TJ6NiHo6A?feature=shared) - The video tutorial that helped in understanding the core concepts of DWA visually.
- **The Original DWA Paper (1997)**: [The Dynamic Window Approach to Collision Avoidance](https://www.ri.cmu.edu/pub_files/pub1/fox_dieter_1997_1/fox_dieter_1997_1.pdf) - The seminal paper by Fox, Burgard, and Thrun. Essential for understanding the fundamental theory.
- **ROS2 Navigation Stack (Nav2)**: [Official Documentation](https://navigation.ros.org/) - Official documentation for Nav2, which shows how a local planner like this one integrates into a complete robotics navigation system.

---

## Extending the Planner
- **Add new cost functions**: Edit `evaluator.py` to introduce new criteria.
- **Support new robots**: Adjust parameters in `dwa_params.yaml` for different kinematics.
- **Integrate with other stacks**: Use standard ROS2 topics for easy integration.
- **Optimize obstacle queries with KD-trees**: For large numbers of obstacles, you can use a KD-tree (e.g., from `scipy.spatial`) in `evaluator.py` to accelerate nearest-neighbor and clearance calculations, improving planner performance in dense environments.

---

## About Me
**Author:** Kota Venkata Abhinash Kumar  
**GitHub:** [AbhinashKumar-kota](https://github.com/AbhinashKumar-kota)  
**Contact:** abhinashkota@gamil.com  
**LinkedIn:** [Kota Abhinash](https://www.linkedin.com/in/kota-abhinash/)

---

## License
MIT
"# dwa_local_planner" 
