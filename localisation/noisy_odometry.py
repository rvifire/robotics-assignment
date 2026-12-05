import math

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster


def normalise_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


class WheelOdometry(Node):
    def __init__(self):
        super().__init__("noisy_odometry")
        self.radius = 0.08  * 1.02 # increment wheel radius for added noise
        self.sep = 0.283
        self.noise = 0.06

        self.rng = np.random.default_rng() # random seed each run

        self.x = self.y = self.th = 0.0
        self.last = None
        self.last_stamp = None

        self.create_subscription(JointState, "/joint_states", self.on_joints, 50)
        self.pub = self.create_publisher(Odometry, "/odom", 10)
        self.tf = TransformBroadcaster(self)

    def on_joints(self, msg):
        try:
            left = msg.position[msg.name.index("left_wheel_joint")]
            right = msg.position[msg.name.index("right_wheel_joint")]
        except ValueError:
            self.get_logger().warning(
                "wheel joints missing from /joint_states", throttle_duration_sec=5.0)
            return

        stamp = msg.header.stamp
        t_now = stamp.sec + stamp.nanosec / 1e9

        if self.last is None:
            self.last, self.last_stamp = (left, right), t_now
            return

        dl = (left - self.last[0]) * self.radius
        dr = (right - self.last[1]) * self.radius
        dt = t_now - self.last_stamp
        self.last, self.last_stamp = (left, right), t_now
        if dt <= 0:
            return   # time went backwards or duplicate message

        if self.noise > 0.0:
            dl *= 1.0 + self.rng.normal(0.0, self.noise)
            dr *= 1.0 + self.rng.normal(0.0, self.noise)

        d = (dl + dr) / 2.0
        dth = (dr - dl) / self.sep
        self.x += d * math.cos(self.th + dth / 2.0)
        self.y += d * math.sin(self.th + dth / 2.0)
        self.th = normalise_angle(self.th + dth)

        self.publish(stamp, d / dt, dth / dt)

    def publish(self, stamp, v, w):
        qz, qw = math.sin(self.th / 2.0), math.cos(self.th / 2.0)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = w
        self.pub.publish(odom)

        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = "odom"
        t.child_frame_id = "base_link"
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf.sendTransform(t)


def main():
    rclpy.init()
    node = WheelOdometry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()