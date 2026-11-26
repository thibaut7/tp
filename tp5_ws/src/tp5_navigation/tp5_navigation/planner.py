"""Navigate to RViz goals using a transient map and A*.

The mapper supplies /map (a new inflated grid for each scan). This node:
  1. Receives a destination from RViz on /goal_pose, in odom.
  2. Plans with A*, simplifies the path and publishes /path for RViz.
  3. Sends intermediate poses to the /move_to_pose action server.
  4. Cancels the movement if the current segment is blocked in two scans.
  5. Replans after reaching the end of a partial path (distant goals).

All ROS operations use callbacks; there are no blocking loops or threads.
"""

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from tp5_interfaces.action import MoveToPose
from tp5_navigation.astar import astar, line_is_free, simplify_path
from tp5_navigation.grid import cell_to_world, world_to_cell


def yaw(q):
    """Return yaw of a quaternion in radians."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))


def make_pose(x, y, theta):
    """Create a PoseStamped goal in odom (metres and radians)."""
    pose = PoseStamped()
    pose.header.frame_id = 'odom'
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.z = math.sin(theta / 2)
    pose.pose.orientation.w = math.cos(theta / 2)
    return pose


class Planner(Node):
    def __init__(self):
        super().__init__('planner')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Keep only the newest local map if path planning takes some time.
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, 1)
        self.create_subscription(PoseStamped, '/goal_pose', self.goal_callback, 10)
        self.path_pub = self.create_publisher(Path, '/path', 10)
        self.move_client = ActionClient(self, MoveToPose, '/move_to_pose')

        self.grid_msg = None
        self.goal = None             # (x, y, yaw) of the FINAL RViz goal
        self.waypoints = []          # Remaining poses on the current path
        self.reaches_goal = False    # False when A* returned a partial path
        self.need_plan = False

        # Only one movement action is active at a time.
        self.current_target = None
        self.goal_handle = None
        self.sending = False
        self.cancelling = False
        self.blocked_scans = 0   # Ignore a single noisy obstacle reading.

    def robot_position(self):
        """Return robot (x, y) in odom, or None if TF is not available."""
        if not self.tf_buffer.can_transform('odom', 'base_footprint', Time()):
            return None
        tf = self.tf_buffer.lookup_transform('odom', 'base_footprint', Time())
        return tf.transform.translation.x, tf.transform.translation.y

    def grid_cell(self, x, y):
        """Convert odom coordinates to cells in the MOST RECENT local map."""
        info = self.grid_msg.info
        return world_to_cell(x, y, info.origin.position.x,
                             info.origin.position.y, info.resolution)

    def map_callback(self, msg):
        """Check the current segment and replan if two scans show blockage.

        Only cost-100 cells block movement. Lower costs encourage extra
        clearance during planning but do not trigger replanning.
        """
        self.grid_msg = msg
        if self.goal is None:
            return

        # The robot may move while a waypoint is being executed. Test the
        # STRAIGHT segment from the current robot pose to that waypoint.
        if self.current_target is not None and not self.need_plan:
            position = self.robot_position()
            if position is not None:
                start = self.grid_cell(*position)
                target = self.grid_cell(self.current_target.pose.position.x,
                                        self.current_target.pose.position.y)
                if not line_is_free(msg.data, msg.info.width, msg.info.height,
                                    start, target):
                    self.blocked_scans += 1
                    if self.blocked_scans >= 2:
                        self.get_logger().info('Segment blocked in two scans: replanning')
                        self.need_plan = True
                        self.cancel_movement()
                else:
                    self.blocked_scans = 0

        # Wait for the movement to stop before sending a different one.
        # Planning on the NEXT map also avoids using an outdated map after
        # the robot has just reached the end of a partial path.
        if self.need_plan and not self.sending and self.goal_handle is None:
            self.need_plan = False
            self.plan_path()

    def goal_callback(self, msg):
        """Save a new RViz target (in odom), replacing the previous one."""
        if msg.header.frame_id != 'odom':
            self.get_logger().warn('Set the RViz Fixed Frame to odom')
            return
        # No use is made of msg.header.stamp (PC clocks need not match).
        self.goal = (msg.pose.position.x, msg.pose.position.y,
                     yaw(msg.pose.orientation))
        self.waypoints = []
        self.blocked_scans = 0
        self.need_plan = True
        self.cancel_movement()
        # The next /map message will start planning.

    def cancel_movement(self):
        """Ask mini_move_base to stop, if it is executing an action."""
        if self.goal_handle is not None and not self.cancelling:
            self.cancelling = True
            self.goal_handle.cancel_goal_async()

    def plan_path(self):
        """Run A*, show the path in RViz, and start the first waypoint."""
        if self.grid_msg is None or self.goal is None:
            return
        position = self.robot_position()
        if position is None:
            self.need_plan = True
            return

        msg = self.grid_msg
        grid = msg.data
        width, height = msg.info.width, msg.info.height
        start = self.grid_cell(*position)
        goal_cell = self.grid_cell(self.goal[0], self.goal[1])

        cells = astar(grid, width, height, start, goal_cell)
        if not cells:
            self.get_logger().warn('Robot is in an inflated obstacle')
            self.goal = None
            self.publish_path([])
            return

        # If the target is not reachable within this scan, A* returns a
        # partial path ending at the reachable cell nearest to the goal.
        self.reaches_goal = (cells[-1] == goal_cell)
        if not self.reaches_goal:
            self.get_logger().info('Goal outside reachable area: using a partial path')
        cells = simplify_path(cells, grid, width, height)

        info = msg.info
        points = [cell_to_world(c, info.origin.position.x,
                                info.origin.position.y, info.resolution)
                  for c in cells[1:]]  # Do not move to the starting cell.

        if self.reaches_goal:
            # Use the exact RViz goal pose instead of the centre of its cell.
            if points:
                points[-1] = (self.goal[0], self.goal[1])
            else:
                points = [(self.goal[0], self.goal[1])]

        if not points:
            self.get_logger().warn('No safe step toward the goal from this scan')
            self.goal = None  # Stop rather than repeatedly planning in place.
            self.publish_path([])
            return

        # Orient each intermediate goal toward the NEXT waypoint. Only the
        # final destination must use the orientation selected in RViz.
        self.waypoints = []
        previous = position
        for i, point in enumerate(points):
            if i + 1 < len(points):
                nxt = points[i + 1]
                heading = math.atan2(nxt[1] - point[1], nxt[0] - point[0])
            elif self.reaches_goal:
                heading = self.goal[2]
            else:
                heading = math.atan2(point[1] - previous[1],
                                     point[0] - previous[0])
            self.waypoints.append(make_pose(point[0], point[1], heading))
            previous = point

        self.publish_path([make_pose(*position, 0.0)] + self.waypoints)
        self.send_next_waypoint()

    def publish_path(self, poses):
        """Show the selected (simplified) waypoints in RViz on /path."""
        path = Path()
        path.header.frame_id = 'odom'
        path.header.stamp = self.get_clock().now().to_msg()
        for pose in poses:
            pose.header.stamp = path.header.stamp
            path.poses.append(pose)
        self.path_pub.publish(path)

    def send_next_waypoint(self):
        """Send one waypoint to mini_move_base without blocking rclpy.spin."""
        if not self.waypoints or self.goal is None or self.need_plan:
            return
        if not self.move_client.server_is_ready():
            self.get_logger().warn('Waiting for /move_to_pose action server')
            self.need_plan = True
            return

        self.current_target = self.waypoints.pop(0)
        self.blocked_scans = 0
        self.current_target.header.stamp = self.get_clock().now().to_msg()
        request = MoveToPose.Goal()
        request.target_pose = self.current_target
        self.sending = True
        future = self.move_client.send_goal_async(request)
        future.add_done_callback(self.goal_accepted)

    def goal_accepted(self, future):
        """Receive the goal handle, then wait for the action result."""
        self.sending = False
        handle = future.result()
        if not handle.accepted:
            self.get_logger().warn('Movement goal rejected')
            self.current_target = None
            self.need_plan = True
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(self.waypoint_finished)

        # The map or RViz goal may have changed during goal acceptance.
        if self.need_plan:
            self.cancel_movement()

    def waypoint_finished(self, future):
        """On arrival, go to the next waypoint or plan another local path."""
        success = future.result().result.success
        self.goal_handle = None
        self.current_target = None
        self.cancelling = False
        self.blocked_scans = 0

        if self.goal is None or self.need_plan:
            return  # Replanning will happen on the next map message.
        if not success:
            self.need_plan = True
            return
        if self.waypoints:
            self.send_next_waypoint()
        elif self.reaches_goal:
            self.get_logger().info('Navigation goal reached')
            self.goal = None
            self.publish_path([])
        else:
            # We reached the closest accessible point in the old local map.
            # A fresh map centred on our new position will reveal more space.
            self.need_plan = True


def main():
    rclpy.init()
    node = Planner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
