#!/usr/bin/env python3
"""Measure callback timing against DDS publisher timestamps on one host."""
import csv
import sys
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def main(path):
    rclpy.init(args=[])
    node = Node("ky123_r6_timing_probe", parameter_overrides=[Parameter("use_sim_time", value=True)])
    with open(path, "w", newline="", buffering=32_768) as target:
        writer = csv.writer(target, lineterminator="\n")
        writer.writerow(("topic", "source_wall_ns", "receive_wall_ns", "callback_wall_ns",
                         "callback_monotonic_ns", "sim_now_ns", "header_sim_ns"))

        def subscribe(topic, msg_type):
            def sample(msg, info):
                wall = time.time_ns()
                tick = time.monotonic_ns()
                header = getattr(msg,"header",None)
                stamp = header.stamp.sec*1_000_000_000+header.stamp.nanosec if header else ""
                writer.writerow((topic,info["source_timestamp"],info["received_timestamp"],
                                 wall,tick,node.get_clock().now().nanoseconds,stamp))
            node.create_subscription(msg_type,topic,sample,qos_profile_sensor_data)

        subscribe("/batch/nav_cmd_vel", Twist)
        subscribe("/scan", LaserScan)
        subscribe("/odom", Odometry)
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__=="__main__":
    main(sys.argv[1])
