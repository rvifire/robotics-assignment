import csv
import json
import math
import os

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

COLOURS = ('red', 'green', 'blue')


class TrialLogger(Node):
    def __init__(self):
        super().__init__('trial_logger')
        # Settings for this run (can be changed with -p name:=value)
        self.declare_parameter('strategy', 'unknown')
        self.declare_parameter('layout', 0)
        self.declare_parameter('timeout', 600.0)
        self.declare_parameter('collision_range', 0.20)
        self.declare_parameter('output', 'results/summary.csv')

        self.last_x = None
        self.last_y = None
        self.distance = 0.0
        self.start_time = None
        self.found = {}
        self.collisions = 0
        self.too_close = False
        self.finished = False

        self.create_subscription(
            PoseStamped, '/evaluation/ground_truth_pose', self.on_pose, 10)
        self.create_subscription(
            String, '/markers/found_ids', self.on_markers, 10)
        self.create_subscription(
            LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_timer(1.0, self.report)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_pose(self, msg):
        if self.start_time is None:
            self.start_time = self.now()
        x = msg.pose.position.x
        y = msg.pose.position.y
        if self.last_x is not None:
            step = math.hypot(x - self.last_x, y - self.last_y)
            if step > 0.001:
                self.distance += step
        self.last_x = x
        self.last_y = y

    def on_markers(self, msg):
        if self.start_time is None or self.finished:
            return
        for colour in json.loads(msg.data):
            if colour not in self.found:
                elapsed = self.now() - self.start_time
                self.found[colour] = elapsed
                self.get_logger().info(
                    f'Found {colour} at {elapsed:.1f} s, distance {self.distance:.2f} m')
        if len(self.found) >= 3:
            self.finish('success')

    def on_scan(self, msg):
        valid = [r for r in msg.ranges if msg.range_min < r < msg.range_max]
        if not valid:
            return
        closest = min(valid)
        limit = self.get_parameter('collision_range').value
        if closest < limit and not self.too_close:
            self.collisions += 1
            self.too_close = True
            self.get_logger().warn(f'Too close to obstacle: {closest:.2f} m')
        elif closest > limit + 0.05:
            self.too_close = False

    def report(self):
        if self.start_time is None or self.finished:
            return
        elapsed = self.now() - self.start_time
        self.get_logger().info(
            f't = {elapsed:.1f} s, distance = {self.distance:.2f} m, '
            f'markers = {len(self.found)}')
        if elapsed > self.get_parameter('timeout').value:
            self.finish('timeout')

    def finish(self, result):
        self.finished = True
        elapsed = self.now() - self.start_time
        row = {
            'strategy': self.get_parameter('strategy').value,
            'layout': self.get_parameter('layout').value,
            'result': result,
            'time_s': round(elapsed, 1),
            'distance_m': round(self.distance, 2),
            'markers_found': len(self.found),
        }
        for colour in COLOURS:
            row[colour + '_s'] = round(self.found[colour], 1) if colour in self.found else ''
        row['collisions'] = self.collisions

        path = self.get_parameter('output').value
        os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
        new_file = not os.path.exists(path)
        with open(path, 'a', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=list(row))
            if new_file:
                writer.writeheader()
            writer.writerow(row)
        self.get_logger().info(f'RUN END: {result}, {row}')


def main():
    rclpy.init()
    node = TrialLogger()
    while rclpy.ok() and not node.finished:
        rclpy.spin_once(node, timeout_sec=0.5)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
