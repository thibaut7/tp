"""
Find the opening between two walls using LaserScan and RANSAC.
"""

import math

import rclpy
from geometry_msgs.msg import Point, PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker

from tp3_interfaces.srv import LocalizeDoorway
from .line_fitting import ransac_line


def yaw(quaternion):
    """
    Convert a ROS orientation quaternion into a planar heading.

    Args:
        quaternion: ``geometry_msgs.msg.Quaternion`` (x, y, z, w).

    Returns:
        Heading around the vertical axis, in radians, between -pi and pi.
    """
    q = quaternion
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))


class DoorwayLocalizer(Node):
    def __init__(self):
        super().__init__('doorway_localizer')

        self.declare_parameter('max_range', 1.5)
        self.declare_parameter('wall_tolerance', 0.10)
        self.scan = None
        
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(LaserScan, '/scan', self.scan_callback,
                                 qos_profile_sensor_data)

        self.create_service(LocalizeDoorway, '/localize_doorway',
                            self.localize_callback)

        self.marker_pub = self.create_publisher(Marker, '/doorway_marker', 10)

    def scan_callback(self, msg):
        """
        Keep the latest laser scan; process it only when asked by the service.
        """
        self.scan = msg

    def localize_callback(self, request, response):
        """
        Detect the doorway and fill the LocalizeDoorway service response.

        Args:
            request: ``LocalizeDoorway.Request`` (empty request).
            response: ``LocalizeDoorway.Response`` to fill.

        Returns:
            The response with:
            - ``success``: True if a doorway was found; otherwise False.
            - ``doorway_pose``: PoseStamped in ``odom``, centered on the gap
              with its x-axis pointing into the next room.
            - ``width``: width of the opening in metres.

        The robot should remain stationary while the scan is processed.
        """
        response.success = False
        if self.scan is None:
            return response

        scan = self.scan
        laser_tf = self.tf_buffer.lookup_transform('odom', scan.header.frame_id, Time())
        robot_tf = self.tf_buffer.lookup_transform('odom', 'base_footprint', Time())
        lx = laser_tf.transform.translation.x
        ly = laser_tf.transform.translation.y
        lyaw = yaw(laser_tf.transform.rotation)
        rx = robot_tf.transform.translation.x
        ry = robot_tf.transform.translation.y

        max_range = self.get_parameter('max_range').value
        tolerance = self.get_parameter('wall_tolerance').value

        points = []
        for i, r in enumerate(scan.ranges):
            if not math.isfinite(r) or r < scan.range_min or r > max_range:
                continue
            angle = scan.angle_min + i * scan.angle_increment
            angle = math.atan2(math.sin(angle), math.cos(angle))
            if abs(angle) > math.pi / 2:
                continue
            x = lx + r * math.cos(lyaw + angle)
            y = ly + r * math.sin(lyaw + angle)
            points.append((x, y))

        result = ransac_line(points)
        if result is None:
            return response
        (a, b, c), inliers = result

        wall = [pt for pt in points if abs(a * pt[0] + b * pt[1] + c) < tolerance]
        wall.sort(key=lambda pt: -b * pt[0] + a * pt[1])
        if len(wall) < 2:
            return response

        gap = 0.0
        p = q = None
        for k in range(len(wall) - 1):
            s1 = -b * wall[k][0] + a * wall[k][1]
            s2 = -b * wall[k + 1][0] + a * wall[k + 1][1]
            if s2 - s1 > gap:
                gap = s2 - s1
                p = wall[k]
                q = wall[k + 1]

        mx = (p[0] + q[0]) / 2
        my = (p[1] + q[1]) / 2
        dist = a * mx + b * my + c
        mx = mx - dist * a
        my = my - dist * b

        nx, ny = a, b
        if nx * (mx - rx) + ny * (my - ry) < 0:
            nx, ny = -a, -b
        h = math.atan2(ny, nx)

        pose = PoseStamped()
        pose.header.frame_id = 'odom'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = mx
        pose.pose.position.y = my
        pose.pose.orientation.z = math.sin(h / 2)
        pose.pose.orientation.w = math.cos(h / 2)

        response.success = True
        response.doorway_pose = pose
        response.width = gap

        self.publish_debug_points(points, inliers, p, q)
        self.publish_marker(pose)

        return response

    def publish_debug_points(self, points, inliers, p, q):
        """
        Publish the measured wall points and chosen gap endpoints to RViz2.

        This function only displays the result of the calculation; it does
        not choose the endpoints or change the doorway localization.

        Args:
            points: List of ``(x, y)`` laser points, in metres in ``odom``.
                This is the same list passed to ``ransac_line()``.
            inliers: List of integer indices returned by ``ransac_line()``.
                ``points[i]`` is the coordinate pair for an inlier ``i``.
            p: ``(x, y)`` coordinates of the first detected gap edge, in
                metres in ``odom``.
            q: ``(x, y)`` coordinates of the second detected gap edge, in
                metres in ``odom``.

        Returns:
            Nothing (``None``). Publishes two ``visualization_msgs/Marker``
            messages to ``/doorway_marker``:

            - Blue small points: all RANSAC inliers (namespace ``debug``, ID 1).
            - Red large points: gap endpoints ``p`` and ``q`` (ID 2).

        To see them, add a *Marker* display for ``/doorway_marker`` in RViz2
        with ``odom`` as the fixed frame. The marker height (z) is for
        visibility only; the input points are 2-D.
        """
        marker = Marker()
        marker.header.frame_id = 'odom'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'debug'
        marker.id = 1
        marker.type = Marker.POINTS
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.03
        marker.scale.y = 0.03
        marker.color.b = 1.0
        marker.color.a = 1.0
        marker.points = [Point(x=points[i][0], y=points[i][1], z=0.05)
                         for i in inliers]
        self.marker_pub.publish(marker)

        marker.id = 2
        marker.scale.x = 0.10
        marker.scale.y = 0.10
        marker.color.r = 1.0
        marker.color.b = 0.0
        marker.points = [Point(x=p[0], y=p[1], z=0.08),
                         Point(x=q[0], y=q[1], z=0.08)]
        self.marker_pub.publish(marker)

    def publish_marker(self, pose):
        """
        Display the doorway center and travel direction as a green arrow.

        Args:
            pose: ``geometry_msgs.msg.PoseStamped`` containing the doorway
                center in ``pose.pose.position`` and the desired robot
                orientation in ``pose.pose.orientation``. In this practical,
                ``pose.header.frame_id`` is ``'odom'``. Positions are in
                metres and orientation is a quaternion.

        Returns:
            Nothing (``None``). Publishes one ``Marker.ARROW`` message on
            ``/doorway_marker`` (namespace ``doorway``, ID 0).

        The arrow begins at the doorway center and points along the pose's
        positive x-axis, into the next room. Its z-coordinate is set to
        0.10 m so that it is visible above the RViz2 ground grid.
        """
        marker = Marker()
        marker.header = pose.header
        marker.ns = 'doorway'
        marker.id = 0
        marker.type = Marker.ARROW
        marker.action = Marker.ADD
        marker.pose = pose.pose
        marker.pose.position.z = 0.10
        marker.scale.x = 0.30
        marker.scale.y = 0.06
        marker.scale.z = 0.06
        marker.color.g = 1.0
        marker.color.a = 1.0
        self.marker_pub.publish(marker)


def main():
    rclpy.init()
    node = DoorwayLocalizer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
