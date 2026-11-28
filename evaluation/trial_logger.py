import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped


class TrialLogger(Node):
    def __init__(self):
        super().__init__('trial_logger')
        self.last_x = None
        self.last_y = None
        self.distance = 0.0
        self.create_subscription(
            PoseStamped, '/evaluation/ground_truth_pose', self.on_pose, 10)
        self.create_timer(1.0, self.report)

    def on_pose(self, msg):
        x = msg.pose.position.x
        y = msg.pose.position.y
        if self.last_x is not None:
            step = math.hypot(x - self.last_x, y - self.last_y)
            if step > 0.001:
                self.distance += step
        self.last_x = x
        self.last_y = y

    def report(self):
        t = self.get_clock().now().nanoseconds / 1e9
        self.get_logger().info(f't = {t:.1f} s, distance = {self.distance:.2f} m')


def main():
    rclpy.init()
    node = TrialLogger()
    rclpy.spin(node)


if __name__ == '__main__':
    main()
