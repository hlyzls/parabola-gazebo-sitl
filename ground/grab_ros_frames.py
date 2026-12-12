#!/usr/bin/env python3
"""Grab one frame from each ROS camera topic for quick inspection."""
import os
import sys

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

WORLD = os.environ.get("WORLD", "parabola_baylands")
MODEL = os.environ.get("MODEL", "rc_cessna_dual_cam_0")
OUT = os.environ.get("OUT", "/mnt/d/parabola/gazebo_sitl_ros2/ground/frames")

topics = {
    "down": f"/world/{WORLD}/model/{MODEL}/link/down_camera_link/sensor/down_camera/image",
    "fpv": f"/world/{WORLD}/model/{MODEL}/link/fpv_camera_link/sensor/fpv_camera/image",
    "annotated": "/parabola/target/annotated",
}


class Grab(Node):
    def __init__(self):
        super().__init__("frame_grabber")
        self.bridge = CvBridge()
        self.got = set()
        self.subs = []
        for name, topic in topics.items():
            self.subs.append(
                self.create_subscription(
                    Image, topic, lambda msg, n=name: self._cb(n, msg), qos_profile_sensor_data
                )
            )

    def _cb(self, name, msg):
        if name in self.got:
            return
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        os.makedirs(OUT, exist_ok=True)
        path = os.path.join(OUT, f"{name}.jpg")
        cv2.imwrite(path, img)
        print(f"SAVED {path} {img.shape}", flush=True)
        self.got.add(name)
        if len(self.got) == len(topics):
            raise SystemExit


def main():
    rclpy.init()
    node = Grab()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
