import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist


D_MAX = 3.0
D_STOP = 0.20
V_MAX = 0.22
W_MAX = 1.5


def clamp(x, low, high):
    return max(low, min(high, x))


class BraitenbergVehicle(Node):

    def __init__(self):
        super().__init__('braitenberg_vehicle')
        self.declare_parameter('mode', 'explore')

        self.sub = self.create_subscription(LaserScan, '/scan', self.process_scan, 10)
        self.filtered_pub = self.create_publisher(LaserScan, '/filtered', 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.left = 1.0
        self.front = 1.0
        self.right = 1.0
        self.left_raw = D_MAX
        self.front_raw = D_MAX
        self.right_raw = D_MAX

        self.start_time = self.get_clock().now()
        self.state = 'EXPLORE'
        self.last_print = ''

        self.kv_love = 0.15
        self.kw_love = 1.0
        self.kv_explore = 0.8
        self.kw1_explore = 0.3
        self.kw2_explore = 1.5
        self.f_explore = 0.1
        self.kv_fear = 0.22
        self.kw_fear = 1.5
        self.kv_aggressive = 0.3
        self.kw_aggressive = 1.5

    def process_scan(self, msg):
        sectors = {'left': (30, 90), 'front': (-15, 15), 'right': (-90, -30)}
        mins = {'left': D_MAX, 'front': D_MAX, 'right': D_MAX}
        index = {'left': [], 'front': [], 'right': []}

        for i, r in enumerate(msg.ranges):
            if math.isnan(r) or math.isinf(r) or r < msg.range_min or r > D_MAX:
                r = D_MAX
            angle = msg.angle_min + i * msg.angle_increment
            angle = math.degrees(math.atan2(math.sin(angle), math.cos(angle)))
            for name, (a, b) in sectors.items():
                if a <= angle <= b:
                    index[name].append(i)
                    mins[name] = min(mins[name], r)

        self.left_raw = mins['left']
        self.front_raw = mins['front']
        self.right_raw = mins['right']
        self.left = self.normalize(self.left_raw, msg.range_min)
        self.front = self.normalize(self.front_raw, msg.range_min)
        self.right = self.normalize(self.right_raw, msg.range_min)

        filtered = LaserScan()
        filtered.header = msg.header
        filtered.angle_min = msg.angle_min
        filtered.angle_max = msg.angle_max
        filtered.angle_increment = msg.angle_increment
        filtered.time_increment = msg.time_increment
        filtered.scan_time = msg.scan_time
        filtered.range_min = msg.range_min
        filtered.range_max = msg.range_max
        ranges = [float('nan')] * len(msg.ranges)
        for name in index:
            for i in index[name]:
                ranges[i] = mins[name]
        filtered.ranges = ranges
        self.filtered_pub.publish(filtered)

        mode = self.get_parameter('mode').value
        if mode == 'love':
            v, w = self.love()
        elif mode == 'explore':
            v, w = self.explore()
        elif mode == 'fear':
            v, w = self.fear()
        elif mode == 'aggressive':
            v, w = self.aggressive()
        elif mode == 'cautious':
            v, w = self.cautious_exploration()
        elif mode == 'wall':
            v, w = self.wall_following()
        elif mode == 'corridor':
            v, w = self.corridor()
        elif mode == 'approach':
            v, w = self.approach()
        elif mode == 'interaction':
            v, w = self.interaction()
        elif mode == 'custom':
            v, w = self.custom()
        else:
            v, w = 0.0, 0.0
        self.publish_cmd(v, w)

    def normalize(self, r, range_min):
        return clamp((r - range_min) / (D_MAX - range_min), 0.0, 1.0)

    def publish_cmd(self, v, w):
        v = clamp(v, -V_MAX, V_MAX)
        w = clamp(w, -W_MAX, W_MAX)
        if self.front_raw < D_STOP and v > 0.0:
            v = 0.0
        cmd = Twist()
        cmd.linear.x = float(v)
        cmd.angular.z = float(w)
        self.cmd_pub.publish(cmd)

    def stop(self):
        self.cmd_pub.publish(Twist())

    def show(self, text):
        if text != self.last_print:
            self.get_logger().info(text)
            self.last_print = text

    def love(self):
        v = self.kv_love * self.front
        w = self.kw_love * (self.right - self.left)
        return v, w

    def explore(self, oscillation=True):
        t = (self.get_clock().now() - self.start_time).nanoseconds / 1e9
        v = self.kv_explore * V_MAX * self.front
        w = self.kw2_explore * (self.left - self.right)
        if oscillation:
            w += self.kw1_explore * math.sin(2 * math.pi * self.f_explore * t)
        return v, w

    def fear(self):
        v = -self.kv_fear * (1 - self.front)
        w = self.kw_fear * (self.left - self.right)
        return v, w

    def aggressive(self):
        v = self.kv_aggressive * (1 - self.front)
        w = self.kw_aggressive * (self.right - self.left)
        return v, w

    def blend(self, a, b, alpha):
        return (1 - alpha) * a[0] + alpha * b[0], (1 - alpha) * a[1] + alpha * b[1]

    def cautious_exploration(self):
        near = 0.3
        far = 0.8
        alpha = clamp((far - self.front_raw) / (far - near), 0.0, 1.0)
        self.show('EXPLORE/FEAR alpha=%.2f' % alpha)
        return self.blend(self.explore(), self.fear(), alpha)

    def wall_following(self):
        near = 0.3
        far = 0.5
        if self.front_raw < 0.3:
            self.show('FEAR')
            return self.fear()
        if self.right_raw > far:
            self.show('LOVE')
            return self.love()
        if self.right_raw < near:
            self.show('EXPLORE')
            return self.explore(False)
        self.show('LOVE + EXPLORE')
        return self.blend(self.love(), self.explore(False), 0.5)

    def corridor(self):
        near = 0.3
        far = 0.7
        alpha = clamp((far - self.front_raw) / (far - near), 0.0, 1.0)
        self.show('EXPLORE/FEAR alpha=%.2f' % alpha)
        return self.blend(self.explore(False), self.fear(), alpha)

    def approach(self):
        d = self.front_raw
        if self.state == 'AGGRESSIVE' and d < 0.9:
            self.state = 'LOVE'
        elif self.state == 'LOVE' and d > 1.1:
            self.state = 'AGGRESSIVE'
        elif self.state == 'LOVE' and d < 0.45:
            self.state = 'STOP'
        elif self.state == 'STOP' and d > 0.55:
            self.state = 'LOVE'
        elif self.state == 'STOP' and d < 0.35:
            self.state = 'FEAR'
        elif self.state == 'FEAR' and d > 0.45:
            self.state = 'STOP'
        elif self.state not in ('AGGRESSIVE', 'LOVE', 'STOP', 'FEAR'):
            self.state = 'AGGRESSIVE'
        self.show(self.state)

        if self.state == 'AGGRESSIVE':
            alpha = clamp((1.5 - d) / (1.5 - 0.9), 0.0, 1.0)
            return self.blend(self.aggressive(), self.love(), alpha)
        if self.state == 'LOVE':
            return self.love()
        if self.state == 'FEAR':
            return self.fear()
        return 0.0, 0.0

    def interaction(self):
        d = self.front_raw
        if self.state == 'EXPLORE' and d < 1.5:
            self.state = 'AGGRESSIVE'
        elif self.state == 'AGGRESSIVE' and d < 0.8:
            self.state = 'LOVE'
        elif self.state == 'AGGRESSIVE' and d > 2.0:
            self.state = 'EXPLORE'
        elif self.state == 'LOVE' and d < 0.3:
            self.state = 'FEAR'
        elif self.state == 'LOVE' and d > 2.0:
            self.state = 'EXPLORE'
        elif self.state == 'FEAR' and d > 1.0:
            self.state = 'EXPLORE'
        elif self.state not in ('EXPLORE', 'AGGRESSIVE', 'LOVE', 'FEAR'):
            self.state = 'EXPLORE'
        self.show(self.state)

        if self.state == 'AGGRESSIVE':
            return self.aggressive()
        if self.state == 'LOVE':
            return self.love()
        if self.state == 'FEAR':
            return self.fear()
        return self.explore()

    def custom(self):
        d = self.front_raw
        side = min(self.left_raw, self.right_raw)
        if d > 1.2 and side > 0.5:
            main = self.explore()
            name = 'EXPLORE'
        else:
            main = self.love()
            name = 'LOVE'
        alpha = clamp((0.5 - d) / (0.5 - 0.25), 0.0, 1.0)
        self.show('%s + FEAR alpha=%.2f' % (name, alpha))
        return self.blend(main, self.fear(), alpha)


def main(args=None):
    rclpy.init(args=args)
    node = BraitenbergVehicle()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.stop()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
