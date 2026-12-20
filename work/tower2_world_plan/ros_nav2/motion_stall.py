#!/usr/bin/env python3
"""Simulate an immobilized drive by holding the Gazebo bridge input at zero."""
import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool


class MotionStall(Node):
    def __init__(self):
        super().__init__("ky123_motion_stall")
        self.active = False
        self.output = self.create_publisher(Twist, "/batch/bridge_cmd_vel", 10)
        self.create_subscription(Twist, "/cmd_vel", self.forward, 10)
        self.create_subscription(Bool, "/batch/inject_motion_stall", self.activate, 10)

    def activate(self, msg):
        self.active = msg.data
        if self.active:
            self.output.publish(Twist())

    def forward(self, msg):
        self.output.publish(Twist() if self.active else msg)


def main():
    rclpy.init()
    node = MotionStall()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
