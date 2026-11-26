"""
Cross a doorway by combining a detection service and two pose goals.
"""

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionServer
from rclpy.node import Node
from rclpy.task import Future

from tp3_interfaces.action import CrossDoorway
from tp3_interfaces.msg import GoalStatus
from tp3_interfaces.srv import LocalizeDoorway


def yaw(quaternion):
    """
    Return the planar heading of a ROS quaternion.

    Args:
        quaternion: ``geometry_msgs.msg.Quaternion`` orientation.

    Returns:
        Heading in radians, between -pi and pi.
    """
    q = quaternion
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))


class DoorwayCrossing(Node):
    def __init__(self):
        super().__init__('doorway_crossing')

        self.client = self.create_client(LocalizeDoorway, '/localize_doorway')

        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)

        self.create_subscription(GoalStatus, '/goal_status', self.status_callback, 10)

        self.action_server = ActionServer(self, CrossDoorway, '/cross_doorway',
                                          self.execute_callback)

        # Used to wait for the two /goal_status messages of each pose goal.
        self.accepted = None
        self.arrived = None
        self.current_goal_id = None

    def status_callback(self, msg):
        """
        Wake up move_to() when the current goal is accepted or reached.
        """
        if self.accepted is None:
            return

        if not msg.arrived and not self.accepted.done():
            self.current_goal_id = msg.goal_id
            self.accepted.set_result(True)
        elif (msg.arrived and msg.goal_id == self.current_goal_id
              and not self.arrived.done()):
            self.arrived.set_result(True)

    async def move_to(self, pose):
        """
        Send one goal to ``mini_move_base`` and wait for it to be reached.

        Args:
            pose: ``geometry_msgs.msg.PoseStamped`` goal, expressed in
                ``odom`` in this practical.

        Returns:
            Nothing (``None``) after ``/goal_status`` confirms that this
            specific goal ID has arrived.

        The first status message (arrived=False) assigns a goal ID; the
        second (arrived=True, same ID) confirms completion. ``await`` lets
        other ROS callbacks run while this function is waiting.
        """
        # Create both futures before publishing: the robot may answer quickly.
        self.accepted = Future()
        self.arrived = Future()
        self.current_goal_id = None
        self.goal_pub.publish(pose)

        # First acknowledgement: goal_id, arrived=False.
        await self.accepted
        # Second acknowledgement: same goal_id, arrived=True.
        await self.arrived
        self.accepted = None
        self.arrived = None

    def offset_pose(self, doorway, distance):
        """
        Compute a waypoint along the doorway's forward direction.

        Args:
            doorway: ``geometry_msgs/PoseStamped`` at the doorway center.
                It is expressed in ``odom``, with its positive x-axis
                pointing toward the next room.
            distance: Signed offset (metres) along the doorway direction.
                A negative value is BEFORE the doorway; a positive value
                is beyond it.

        Returns:
            New ``geometry_msgs/PoseStamped`` in ``odom`` with its
            position translated by ``distance`` and the SAME orientation
            as ``doorway``.
        """
        theta = yaw(doorway.pose.orientation)
        pose = PoseStamped()
        pose.header = doorway.header
        pose.pose.position.x = doorway.pose.position.x + distance * math.cos(theta)
        pose.pose.position.y = doorway.pose.position.y + distance * math.sin(theta)
        pose.pose.orientation = doorway.pose.orientation
        return pose

    def feedback(self, handle, phase):
        """
        Publish a short progress message for the crossing action.

        Args:
            handle: Current ROS 2 action goal handle.
            phase: String describing the phase (``'DETECT'``, ``'APPROACH'``
                or ``'CROSS'``).

        Returns:
            Nothing (``None``); publishes ``CrossDoorway.Feedback``.
        """
        handle.publish_feedback(CrossDoorway.Feedback(phase=phase))

    async def execute_callback(self, handle):
        """
        Detect a doorway and cross it using two successive pose goals.

        Args:
            handle: The ROS 2 action goal handle for ``/cross_doorway``.

        Returns:
            ``CrossDoorway.Result`` indicating whether crossing succeeded.

        Use ``await`` when calling the service or waiting for a waypoint;
        this allows the regular ``rclpy.spin()`` to process callbacks.
        The provided ``move_to()`` helper waits for the matching goal ID.
        """
        result = CrossDoorway.Result()

        self.feedback(handle, 'DETECT')
        response = await self.client.call_async(LocalizeDoorway.Request())
        if not response.success:
            handle.abort()
            result.success = False
            result.message = 'No doorway found'
            return result

        approach = self.offset_pose(response.doorway_pose, -0.30)
        clear = self.offset_pose(response.doorway_pose, 0.40)

        self.feedback(handle, 'APPROACH')
        await self.move_to(approach)

        self.feedback(handle, 'CROSS')
        await self.move_to(clear)

        handle.succeed()
        result.success = True
        result.message = 'Doorway crossed'
        return result


def main():
    rclpy.init()
    node = DoorwayCrossing()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
