"""Provided pose controller for TP5 (ROS 2 Humble).

The action /move_to_pose accepts a PoseStamped in odom. It moves the
TurtleBot3 in three phases: turn toward the goal, drive, turn to the final
orientation. A timer updates /cmd_vel from TF; the action can be canceled.

No navigation or obstacle avoidance is done here. That is the planner's job.
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.node import Node
from rclpy.task import Future
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from tp5_interfaces.action import MoveToPose


def yaw(q):
    """Return the yaw angle (radians) of a ROS quaternion."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))


def angle_diff(a, b):
    """Shortest signed angular difference a - b, in [-pi, pi]."""
    return math.atan2(math.sin(a - b), math.cos(a - b))


def limit(value, maximum):
    """Limit a velocity to the interval [-maximum, maximum]."""
    return max(-maximum, min(maximum, value))


class MiniMoveBase(Node):
    def __init__(self):
        super().__init__('mini_move_base')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.server = ActionServer(
            self, MoveToPose, '/move_to_pose', self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback)

        self.active_goal = None   # Action goal handle; only one at a time
        self.target = None        # (x, y, theta) in odom
        self.phase = 0            # 0: rotate, 1: translate, 2: final rotation
        self.finished = None      # Future completed by the control timer
        self.create_timer(0.05, self.control_callback)  # 20 Hz

    def goal_callback(self, request):
        """Do not start a second movement until the previous one ends."""
        if self.active_goal is not None:
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        """Allow the planner to interrupt the current motion."""
        return CancelResponse.ACCEPT

    async def execute_callback(self, goal_handle):
        """Start the controller, then wait while the timer controls the robot.

        Awaiting a Future does not block rclpy.spin(): the timer can still
        receive TF and publish velocities on the same single-threaded node.
        """
        self.active_goal = goal_handle
        pose = goal_handle.request.target_pose
        result = MoveToPose.Result()

        # The planner always supplies odom-frame poses.
        if pose.header.frame_id != 'odom':
            self.cmd_pub.publish(Twist())
            goal_handle.abort()
            result.success = False
            self.active_goal = None
            return result

        p = pose.pose.position
        self.target = (p.x, p.y, yaw(pose.pose.orientation))
        self.phase = 0
        self.finished = Future()

        reached = await self.finished
        self.cmd_pub.publish(Twist())  # A zero Twist stops the robot.

        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
        elif reached:
            goal_handle.succeed()
        else:
            goal_handle.abort()

        result.success = reached and not goal_handle.is_cancel_requested
        self.target = None
        self.finished = None
        self.active_goal = None
        return result

    def control_callback(self):
        """Compute a velocity command every 50 ms from the current TF pose."""
        if self.active_goal is None or self.finished is None:
            return

        # When canceled, stop immediately and wake the action callback.
        if self.active_goal.is_cancel_requested:
            self.cmd_pub.publish(Twist())
            if not self.finished.done():
                self.finished.set_result(False)
            return

        if self.finished.done():
            return

        if not self.tf_buffer.can_transform('odom', 'base_footprint', Time()):
            self.cmd_pub.publish(Twist())
            return

        tf = self.tf_buffer.lookup_transform('odom', 'base_footprint', Time())
        x = tf.transform.translation.x
        y = tf.transform.translation.y
        theta = yaw(tf.transform.rotation)
        gx, gy, gtheta = self.target

        distance = math.hypot(gx - x, gy - y)
        direction = math.atan2(gy - y, gx - x)
        heading_error = angle_diff(direction, theta)

        cmd = Twist()  # Unused velocities stay zero.

        # Phase 0: face the goal position.
        if self.phase == 0:
            if distance < 0.04 or abs(heading_error) < 0.07:
                self.phase = 1
            else:
                cmd.angular.z = limit(2.0 * heading_error, 0.5)

        # Phase 1: drive to the goal, with small heading corrections.
        if self.phase == 1:
            if distance < 0.04:
                self.phase = 2
            else:
                cmd.linear.x = min(0.08, 0.6 * distance) * max(0.0, math.cos(heading_error))
                cmd.angular.z = limit(2.0 * heading_error, 0.5)

        # Phase 2: match the requested final orientation.
        if self.phase == 2:
            error = angle_diff(gtheta, theta)
            if abs(error) < 0.07:
                self.cmd_pub.publish(Twist())
                self.finished.set_result(True)
                return
            cmd.angular.z = limit(2.0 * error, 0.5)

        self.cmd_pub.publish(cmd)
        feedback = MoveToPose.Feedback()
        feedback.distance_remaining = float(distance)
        self.active_goal.publish_feedback(feedback)


def main():
    rclpy.init()
    node = MiniMoveBase()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.cmd_pub.publish(Twist())
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
