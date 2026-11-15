import json

import cv2
import numpy as np
import rclpy
import message_filters
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String, Int32, Bool
from std_srvs.srv import Trigger


class MarkerDetector(Node):
    def __init__(self):
        super().__init__("marker_detector")
        self.bridge = CvBridge()
        self.camera = None
        self.found = set()
        self.streak = dict.fromkeys(("red", "green", "blue"), 0)
        self.last_stamp = None
        self.reset_stamp = float("-inf")

        self.ids_pub = self.create_publisher(
            String, "/markers/found_ids", 10)
        self.count_pub = self.create_publisher(
            Int32, "/markers/found_count", 10)
        self.all_pub = self.create_publisher(
            Bool, "/markers/all_found", 10)

        self.info_sub = self.create_subscription(
            CameraInfo, "/camera/camera_info",
            self.receive_info, qos_profile_sensor_data)
        self.rgb_sub = message_filters.Subscriber(
            self, Image, "/camera/image",
            qos_profile=qos_profile_sensor_data)
        self.depth_sub = message_filters.Subscriber(
            self, Image, "/camera/depth_image",
            qos_profile=qos_profile_sensor_data)
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.rgb_sub, self.depth_sub], queue_size=10, slop=0.03)
        self.sync.registerCallback(self.detect)

        self.reset_service = self.create_service(
            Trigger, "/markers/reset", self.reset)
        self.timer = self.create_timer(1.0, self.publish_status)
        self.get_logger().info("Detector started. Waiting for camera data.")

    def receive_info(self, msg):
        if msg.k[0] > 0 and msg.k[4] > 0:
            self.camera = msg

    def publish_status(self):
        self.ids_pub.publish(String(data=json.dumps(sorted(self.found))))
        self.count_pub.publish(Int32(data=len(self.found)))
        self.all_pub.publish(Bool(data=len(self.found) == 3))

    def reset(self, request, response):
        self.found.clear()
        self.streak = dict.fromkeys(self.streak, 0)
        self.reset_stamp = self.get_clock().now().nanoseconds / 1e9
        self.last_stamp = None
        self.publish_status()
        response.success = True
        response.message = "Detection history cleared."
        self.get_logger().info(response.message)
        return response

    def detect(self, rgb_msg, depth_msg):
        if self.camera is None:
            return

        stamp = rgb_msg.header.stamp.sec + rgb_msg.header.stamp.nanosec / 1e9
        if stamp <= self.reset_stamp:
            return
        if self.last_stamp is not None:
            gap = stamp - self.last_stamp
            if gap <= 0 or gap > 0.25:
                self.streak = dict.fromkeys(self.streak, 0)
        self.last_stamp = stamp

        rgb = self.bridge.imgmsg_to_cv2(rgb_msg, "bgr8")
        depth = self.bridge.imgmsg_to_cv2(depth_msg, "passthrough")

        if depth_msg.encoding == "16UC1":
            depth = depth.astype(np.float32) / 1000.0
        elif depth_msg.encoding != "32FC1":
            self.streak = dict.fromkeys(self.streak, 0)
            return

        height, width = rgb.shape[:2]
        if (depth.shape != (height, width)
                or self.camera.width != width
                or self.camera.height != height):
            self.streak = dict.fromkeys(self.streak, 0)
            return

        hsv = cv2.cvtColor(rgb, cv2.COLOR_BGR2HSV)
        masks = {
            "red": (
                cv2.inRange(hsv, (0, 100, 40), (10, 255, 255))
                | cv2.inRange(hsv, (170, 100, 40), (179, 255, 255))
            ),
            "green": cv2.inRange(hsv, (40, 100, 40), (85, 255, 255)),
            "blue": cv2.inRange(hsv, (100, 100, 40), (135, 255, 255)),
        }

        fx, fy = self.camera.k[0], self.camera.k[4]
        cx, cy = self.camera.k[2], self.camera.k[5]

        for color, mask in masks.items():
            if color in self.found:
                continue

            distance = None
            contours, _ = cv2.findContours(
                mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

            if contours:
                contour = max(contours, key=cv2.contourArea)
                if cv2.contourArea(contour) >= 100:
                    region = np.zeros_like(mask)
                    cv2.drawContours(region, [contour], -1, 255, -1)
                    region = cv2.erode(
                        region, np.ones((3, 3), dtype=np.uint8))

                    valid = (
                        (region > 0) & (mask > 0)
                        & np.isfinite(depth) & (depth > 0)
                    )
                    rows, cols = np.nonzero(valid)
                    if len(rows) >= 20:
                        z = depth[rows, cols]
                        x = (cols - cx) * z / fx
                        y = (rows - cy) * z / fy
                        ranges = np.sqrt(x*x + y*y + z*z)
                        distance = float(np.median(ranges))

            if distance is not None and distance <= 1.0:
                self.streak[color] += 1
            else:
                self.streak[color] = 0

            if self.streak[color] >= 3:
                self.found.add(color)
                self.get_logger().info(
                    f"FOUND {color}: range={distance:.3f} m; "
                    f"total={len(self.found)}/3")
                self.publish_status()


def main():
    rclpy.init()
    node = MarkerDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
