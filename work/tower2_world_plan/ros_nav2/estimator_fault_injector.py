#!/usr/bin/env python3
"""Gazebo-only fault relay for the public filtered odometry or map->odom TF."""
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage


class EstimatorFaultInjector(Node):
    def __init__(self):
        super().__init__("ky123_estimator_injector")
        self.fault = self.declare_parameter("fault", "odom-stop").value
        self.active = False
        self.pose = None
        self.jump_m = float(self.declare_parameter("jump_m", 0.0).value)
        if self.fault in ("tf-loss", "pose-jump"):
            self.output = self.create_publisher(TFMessage, "/tf", 100)
            self.create_subscription(TFMessage, "/batch/tf_pristine", self.forward_tf, 100)
        elif self.fault in ("odom-stop", "odom-freeze"):
            self.output = self.create_publisher(Odometry, "/odom", 10)
            self.create_subscription(Odometry, "/batch/odom_pristine", self.forward_odom, qos_profile_sensor_data)
        else:
            raise ValueError("Jenis injeksi estimator tidak valid.")
        self.create_subscription(Bool, "/batch/inject_estimator_fault", self.activate, 10)

    def activate(self, msg):
        self.active = msg.data

    def forward_odom(self, msg):
        if self.active:
            if self.fault == "odom-stop" or self.pose is None:
                return
            msg.pose = self.pose
        else:
            self.pose = msg.pose
        self.output.publish(msg)

    def forward_tf(self, msg):
        if self.active:
            if self.fault == "tf-loss":
                msg.transforms = [t for t in msg.transforms if not
                                  (t.header.frame_id == "map" and t.child_frame_id == "odom")]
            else:
                for tf in msg.transforms:
                    if (tf.header.frame_id, tf.child_frame_id) == ("map", "odom"):
                        tf.transform.translation.x += self.jump_m
        if msg.transforms:
            self.output.publish(msg)


def main():
    rclpy.init()
    node = EstimatorFaultInjector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
