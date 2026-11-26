"""
Move to a pose using three phases: rotate, translate, rotate.
"""

import math

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from tp3_interfaces.msg import GoalStatus


def yaw(quaternion):
    """Return the planar heading of a ROS quaternion.

    Args:
        quaternion: ``geometry_msgs.msg.Quaternion`` orientation.

    Returns:
        Angle about the vertical axis, in radians (-pi to pi).
    """
    q = quaternion
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))


def angle_diff(a, b):
    """Compute the shortest signed angular difference from ``b`` to ``a``.

    Args:
        a: Desired angle in radians.
        b: Current angle in radians.

    Returns:
        ``a - b`` normalized to the interval [-pi, pi], in radians.
    """
    return math.atan2(math.sin(a - b), math.cos(a - b))


def limit(value, maximum):
    """Limit a signed velocity without changing its sign.

    Args:
        value: Requested velocity (m/s for linear, rad/s for angular).
        maximum: Positive maximum magnitude, in the same units as ``value``.

    Returns:
        Velocity clipped to the interval [-maximum, maximum].
    """
    return max(-maximum, min(maximum, value))


class MiniMoveBase(Node):
    def __init__(self):
        super().__init__('mini_move_base')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(PoseStamped, '/goal_pose', self.goal_callback, 10)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_pub = self.create_publisher(GoalStatus, '/goal_status', 10)
        self.create_timer(0.05, self.control_callback)

        self.goal = None         # (x, y, theta) in the odom frame
        self.phase = 0           # 0: first turn, 1: forward, 2: final turn
        self.goal_id = 0         # Each received goal has a different number.

    def robot_pose(self):
        """Return the current robot pose in the odom frame.

        Returns:
            A tuple ``(x, y, theta)``:
            - x, y: position of ``base_footprint`` in ``odom`` (metres).
            - theta: robot heading in ``odom`` (radians).

        Use TF to look up the latest transform from ``base_footprint`` to
        ``odom``. The provided ``yaw()`` helper converts its quaternion to
        a planar heading angle.
        """
        tf = self.tf_buffer.lookup_transform('odom', 'base_footprint', Time())
        x = tf.transform.translation.x
        y = tf.transform.translation.y
        theta = yaw(tf.transform.rotation)
        return x, y, theta

    def goal_callback(self, msg):
        """Receive a PoseStamped goal and prepare the movement.

        Args:
            msg: ``geometry_msgs/PoseStamped`` published on ``/goal_pose``.
                The pose is expressed in ``msg.header.frame_id``.

        Store ``self.goal`` as ``(x, y, theta)`` in ``odom``; then start the
        first phase. A new goal must get a new ``goal_id`` and be reported
        on ``/goal_status`` with ``arrived=False``.
        """
        tf = self.tf_buffer.lookup_transform('odom', msg.header.frame_id, Time())
        tx = tf.transform.translation.x
        ty = tf.transform.translation.y
        tyaw = yaw(tf.transform.rotation)

        px = msg.pose.position.x
        py = msg.pose.position.y
        x = tx + math.cos(tyaw) * px - math.sin(tyaw) * py
        y = ty + math.sin(tyaw) * px + math.cos(tyaw) * py
        theta = tyaw + yaw(msg.pose.orientation)

        self.goal = (x, y, theta)
        self.phase = 0
        self.goal_id += 1

        status = GoalStatus()
        status.goal_id = self.goal_id
        status.arrived = False
        self.status_pub.publish(status)

    def control_callback(self):
        """Update the closed-loop controller, called every 0.05 seconds.

        Phase 0: turn toward the target position.
        Phase 1: drive to the target position (correcting the heading).
        Phase 2: turn to the target's requested final orientation.

        Publish a ``Twist`` command on ``/cmd_vel`` at each control step.
        When the target pose is reached, publish a zero ``Twist`` and a
        ``GoalStatus`` with ``arrived=True`` and the current ``goal_id``.
        """
        if self.goal is None:
            return

        x, y, theta = self.robot_pose()
        gx, gy, gtheta = self.goal
        d = math.hypot(gx - x, gy - y)
        alpha = math.atan2(gy - y, gx - x)
        k_d = 0.5
        k_theta = 1.0
        dist_tol = 0.05
        angle_tol = 0.05
        cmd = Twist()

        if self.phase == 0:
            e = angle_diff(alpha, theta)
            cmd.angular.z = limit(k_theta * e, 0.5)
            if d < dist_tol:
                self.phase = 2
            elif abs(e) < angle_tol:
                self.phase = 1

        if self.phase == 1:
            e = angle_diff(alpha, theta)
            cmd.linear.x = limit(k_d * d, 0.2)
            cmd.angular.z = limit(k_theta * e, 0.5)
            if d < dist_tol:
                cmd = Twist()
                self.phase = 2

        if self.phase == 2:
            e = angle_diff(gtheta, theta)
            cmd.linear.x = 0.0
            cmd.angular.z = limit(k_theta * e, 0.5)
            if abs(e) < angle_tol:
                cmd = Twist()
                self.goal = None
                status = GoalStatus()
                status.goal_id = self.goal_id
                status.arrived = True
                self.status_pub.publish(status)

        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = MiniMoveBase()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
