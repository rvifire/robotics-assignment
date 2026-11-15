from threading import Lock

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from gz.transport13 import Node as GazeboNode
from gz.msgs10.pose_v_pb2 import Pose_V


class GroundTruth(Node):
    def __init__(self):
        super().__init__("ground_truth_publisher")
        self.publisher = self.create_publisher(
            PoseStamped, "/evaluation/ground_truth_pose", 10
        )
        self.lock = Lock()
        self.pending = None
        self.reported = False
        self.topic = "/world/group6_indoor/dynamic_pose/info"
        self.gz_node = GazeboNode()

        if not self.gz_node.subscribe(Pose_V, self.topic, self.receive):
            raise RuntimeError("Could not subscribe to Gazebo poses.")

        self.timer = self.create_timer(0.02, self.publish_pending)
        self.get_logger().info("Waiting for junhui_robot ground truth.")

    def receive(self, message):
        for pose in message.pose:
            if pose.name != "junhui_robot":
                continue

            output = PoseStamped()
            output.header.frame_id = "world"
            output.header.stamp.sec = message.header.stamp.sec
            output.header.stamp.nanosec = message.header.stamp.nsec

            output.pose.position.x = pose.position.x
            output.pose.position.y = pose.position.y
            output.pose.position.z = pose.position.z
            output.pose.orientation.x = pose.orientation.x
            output.pose.orientation.y = pose.orientation.y
            output.pose.orientation.z = pose.orientation.z
            output.pose.orientation.w = pose.orientation.w

            with self.lock:
                self.pending = output
            break

    def publish_pending(self):
        with self.lock:
            output = self.pending
            self.pending = None

        if output is None:
            return

        self.publisher.publish(output)
        if not self.reported:
            self.get_logger().info(
                "Publishing /evaluation/ground_truth_pose in world frame."
            )
            self.reported = True


def main():
    rclpy.init()
    node = GroundTruth()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.gz_node.unsubscribe(node.topic)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
