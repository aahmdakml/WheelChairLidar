#!/usr/bin/env python3
"""Apply the recorded model pose to a paused Gazebo replay world."""
import argparse
import math
import time
import xml.etree.ElementTree as ET

import rclpy
from gz.msgs.boolean_pb2 import Boolean
from gz.msgs.pose_pb2 import Pose
from gz.transport import Node as GazeboNode
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage


class RecordedPose(Node):
    def __init__(self, world):
        super().__init__("ky123_gazebo_replay_pose")
        self.transport = GazeboNode()
        self.service = f"/world/{world}/set_pose"
        self.applied = False
        self.next_warning = 0.0
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(TFMessage, "/gazebo/ky123_pose", self.update_pose, qos)

    def update_pose(self, msg):
        for transform in msg.transforms:
            if transform.child_frame_id != "mysella_ky123":
                continue
            p, q = transform.transform.translation, transform.transform.rotation
            values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
            if not all(map(math.isfinite, values)):
                return
            target = Pose(name=transform.child_frame_id)
            target.position.x, target.position.y, target.position.z = p.x, p.y, p.z
            target.orientation.x, target.orientation.y, target.orientation.z, target.orientation.w = q.x, q.y, q.z, q.w
            ok, reply = self.transport.request(self.service, target, Pose, Boolean, 120)
            if ok and reply.data:
                if not self.applied:
                    self.get_logger().info("Pose rosbag diterapkan pada world replay.")
                    self.applied = True
                return
            now = time.monotonic()
            if now >= self.next_warning:
                self.get_logger().warn("Menunggu layanan set_pose pada world replay Gazebo.")
                self.next_warning = now + 3
            return


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sdf")
    args = parser.parse_args()
    world = ET.parse(args.sdf).find("world")
    rclpy.init()
    relay = RecordedPose(world.attrib["name"])
    relay.get_logger().info("Menunggu pose aktual dari rosbag.")
    try:
        rclpy.spin(relay)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        relay.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
