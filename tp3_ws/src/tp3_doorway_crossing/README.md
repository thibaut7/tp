# TP3 — Student skeleton (ROS 2 Humble)

This workspace is the starting point for the **Autonomous Doorway Crossing**
worksheet. It contains only `src/` and four ROS 2 packages. The TurtleBot3
bringup must already be running on the robot.

## Build and launch

```bash
# On your laptop:
scp tp3_ws.zip turtlebot@192.168.50.1:/home/turtlebot/
ssh turtlebot@192.168.50.1

# On the robot:
unzip tp3_ws
cd tp3_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch tp3_doorway_crossing tp3.launch.py
```

Repeat `source ~/tp3_ws/install/setup.bash` in **every new terminal** on the
robot.

## Packages and work to do

- **tp3_interfaces**: The ready-to-use `GoalStatus.msg`, `LocalizeDoorway.srv`
  and `CrossDoorway.action`. Do not modify these files.
- **tp3_mini_move_base**: Implement TF initialization/lookup, conversion of
  `/goal_pose` to `odom`, three-phase closed-loop motion, and `/goal_status`.
  Follow the TODOs in `mini_move_base.py`.
- **tp3_doorway_localizer**: Implement the `/localize_doorway` service handler,
  including TF, LaserScan conversion, RANSAC usage, and doorway geometry.
  Follow the TODOs in `doorway_localizer.py`.
- **tp3_doorway_crossing**: Implement the waypoint offsets and the
  `CrossDoorway` action handler. Follow the TODOs in `doorway_crossing.py`.

The provided `ransac_line()` implementation, visualization functions,
`yaw()`, `angle_diff()`, `limit()`, goal-status callbacks, and `move_to()`
helper are complete. Read their docstrings for input and output formats.

**TF note:** The TF imports are provided, but TF buffer/listener creation,
lookup, and pose transformations are deliberately left to students. The
worksheet explains these steps.

## Test commands

RViz2: Fixed Frame `odom`; add RobotModel, LaserScan (`/scan`, Best Effort),
Marker (`/doorway_marker`), and optionally TF. Use *2D Goal Pose* to send
poses on `/goal_pose`.

```bash
ros2 service call /localize_doorway tp3_interfaces/srv/LocalizeDoorway '{}'
ros2 action send_goal /cross_doorway tp3_interfaces/action/CrossDoorway '{}' --feedback
```

Only standard ROS 2 Humble Python packages and the Python standard library
are required. The launch file starts the three practical nodes, not the
TurtleBot3 driver. No mapping, obstacle avoidance, or localization algorithm
is included.
