"""Build a new local occupancy grid from each LiDAR scan.

There is NO mapping history: each scan replaces the previous map. The grid
is centred on the robot, but its axes stay aligned with odom. Only obstacle
endpoints are marked; unobserved cells are provisionally treated as free.
The published costmap has 100 for forbidden cells, and gradually decreasing
costs around them. No maps or observations are accumulated over time.
"""

import math

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, QoSProfile, ReliabilityPolicy)
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from tp5_navigation.grid import gaussian_blur, inflate, world_to_cell


def yaw(q):
    """Yaw angle of a ROS quaternion, in radians."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))


class LocalMapper(Node):
    def __init__(self):
        super().__init__('local_mapper')

        # The parameters can be tuned without changing Python code.
        self.declare_parameter('map_size', 5.0)          # metres, square grid
        self.declare_parameter('resolution', 0.05)       # metres per cell
        self.declare_parameter('max_range', 2.4)         # metres
        self.declare_parameter('inflation_radius', 0.12)  # forbidden radius (m)
        self.declare_parameter('blur_sigma', 0.15)        # Gaussian width (m)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        # RViz's Map display can subscribe after the mapper has started.
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', map_qos)
        # Keep only the newest scan: never process a queue of outdated scans
        # if constructing one costmap happens to take too long.
        scan_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(LaserScan, '/scan', self.scan_callback, scan_qos)

    def scan_callback(self, scan):
        """Create and publish a fresh, smooth costmap using ONLY this scan."""
        # Both transforms are calculated on the robot, where TF clocks agree.
        # Time() means the latest available TF (no dependence on PC time).
        if not self.tf_buffer.can_transform('odom', 'base_footprint', Time()):
            return
        if not self.tf_buffer.can_transform('odom', scan.header.frame_id, Time()):
            return

        robot_tf = self.tf_buffer.lookup_transform('odom', 'base_footprint', Time())
        laser_tf = self.tf_buffer.lookup_transform('odom', scan.header.frame_id, Time())

        res = float(self.get_parameter('resolution').value)
        size = float(self.get_parameter('map_size').value)
        max_range = float(self.get_parameter('max_range').value)
        inflation = float(self.get_parameter('inflation_radius').value)
        blur_sigma = float(self.get_parameter('blur_sigma').value)
        width = height = int(size / res)

        # Move the map origin with the robot, but keep the grid axes in odom.
        robot_x = robot_tf.transform.translation.x
        robot_y = robot_tf.transform.translation.y
        origin_x = robot_x - width * res / 2
        origin_y = robot_y - height * res / 2

        grid = [0] * (width * height)
        laser_x = laser_tf.transform.translation.x
        laser_y = laser_tf.transform.translation.y
        laser_yaw = yaw(laser_tf.transform.rotation)

        for i, distance in enumerate(scan.ranges):
            if not math.isfinite(distance):
                continue
            if distance < scan.range_min or distance > scan.range_max:
                continue
            if distance > max_range:
                continue
            angle = scan.angle_min + i * scan.angle_increment
            x = laser_x + distance * math.cos(laser_yaw + angle)
            y = laser_y + distance * math.sin(laser_yaw + angle)
            col, row = world_to_cell(x, y, origin_x, origin_y, res)
            if 0 <= col < width and 0 <= row < height:
                grid[row * width + col] = 100

        # Expand the LiDAR hits by the robot's safety radius.
        # These cells are forbidden to the path planner (cost 100).
        grid = inflate(grid, width, height, res, inflation)

        # Blur the inflated map to create a smooth cost around obstacles.
        # sigma is specified in metres, but the filter needs grid cells.
        blurred = gaussian_blur(grid, width, height, blur_sigma / res)

        # Keep inflated cells strictly forbidden. Everywhere else, the
        # blurred values make travelling near obstacles more expensive.
        for i in range(len(grid)):
            grid[i] = max(grid[i], round(blurred[i]))

        msg = OccupancyGrid()
        msg.header.frame_id = 'odom'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = res
        msg.info.width = width
        msg.info.height = height
        msg.info.origin.position.x = origin_x
        msg.info.origin.position.y = origin_y
        msg.info.origin.orientation.w = 1.0
        msg.data = grid
        self.map_pub.publish(msg)


def main():
    rclpy.init()
    node = LocalMapper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
