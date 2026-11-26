# TP5 — Local navigation using A* (ROS 2 Humble)

This is the **student workspace**. All nodes run on the TurtleBot3; RViz runs on the computer.
The previous practical's `mini_move_base` is already provided as a ROS 2 action server.

## Build and start

```bash
cd ~/tp5_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch tp5_navigation tp5.launch.py
```

Source `~/tp5_ws/install/setup.bash` in every new robot terminal.
The TurtleBot3 bringup must already be running.

## Work to complete

- `tp5_navigation/tp5_navigation/local_mapper.py` — Exercise 1: convert current LiDAR measurements to occupied grid cells. TF, map creation, inflation, Gaussian blur, and publication are provided.
- `tp5_navigation/tp5_navigation/astar.py` — Exercise 2: implement the heuristic, cost updates, predecessor tracking, partial-goal selection, and path reconstruction. The priority queue, neighbour generation, path simplification, and obstacle checking are provided.

All student tasks are marked `TODO`. See the worksheet for equations and testing instructions.

## Interfaces

| Name | ROS type | Meaning |
| --- | --- | --- |
| `/scan` | `sensor_msgs/msg/LaserScan` | Laser data |
| `/map` | `nav_msgs/msg/OccupancyGrid` | Latest robot-centred costmap in `odom` |
| `/goal_pose` | `geometry_msgs/msg/PoseStamped` | Destination from RViz (`odom`) |
| `/path` | `nav_msgs/msg/Path` | Planned waypoints for RViz |
| `/move_to_pose` | `tp5_interfaces/action/MoveToPose` | Provided waypoint controller |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Robot velocities |

The map is replaced on every scan; no observations are accumulated. A cell value of 100 is forbidden; lower values are traversable, with increasing cost near obstacles. NumPy is used **only** in the supplied blur helper.

**Safety:** `mini_move_base` has no independent collision sensor. Check the map and path in RViz before commanding navigation; test at low speeds with someone ready to stop the robot.
