#!/usr/bin/env python3
"""Simulator-only scan forwarding and velocity permit, with a latched loss-of-scan stop."""
import json
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String


class ScanSupervisor(Node):
    def __init__(self):
        super().__init__("ky123_scan_supervisor", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.warn_s = self.declare_parameter("warn_s", 0.45).value
        self.critical_s = self.declare_parameter("critical_s", 0.75).value
        if not 0 < self.warn_s < self.critical_s:
            raise ValueError("Batas freshness scan tidak valid.")
        self.command = Twist()
        self.command_time = None
        self.latest = None
        self.drop = False
        self.latched = False
        self.last_status = None
        self.state = self.create_publisher(String, "/batch/scan_supervisor", 10)
        self.output = self.create_publisher(Twist, "/cmd_vel", 10)
        self.scan = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/batch/raw_scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Twist, "/batch/nav_cmd_vel", self.on_command, 10)
        self.create_subscription(Bool, "/batch/inject_scan_dropout", self.on_fault, 10)
        self.create_timer(0.05, self.step)

    def on_scan(self, msg):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if self.drop or not msg.ranges or (self.latest is not None and stamp <= self.latest):
            return
        self.latest = stamp
        self.scan.publish(msg)

    def on_command(self, msg):
        if all(map(math.isfinite, (msg.linear.x, msg.angular.z))):
            self.command, self.command_time = msg, self.get_clock().now().nanoseconds

    def on_fault(self, msg):
        self.drop = msg.data

    def step(self):
        now = self.get_clock().now().nanoseconds
        age = (now - self.latest) / 1e9 if self.latest is not None else None
        if age is not None and age >= self.critical_s:
            self.latched = True
        if age is None or age < 0:
            status = "waiting"
        elif self.latched:
            status = "critical"
        elif age >= self.warn_s:
            status = "warning"
        else:
            status = "normal"
        permit = status in ("normal", "warning")
        current = self.command_time is not None and 0 <= now - self.command_time <= 350_000_000
        result = self.command if permit and current else Twist()
        self.output.publish(result)
        self.state.publish(String(data=json.dumps({
            "stamp_ns": now, "state": status, "scan_age_s": age, "permit": permit,
            "injecting": self.drop, "v_out": result.linear.x, "w_out": result.angular.z,
        })))
        if status != self.last_status:
            self.get_logger().info(f"{status} pada {now / 1e9:.3f} s; permit={permit}.")
            self.last_status = status


def main():
    rclpy.init()
    node = ScanSupervisor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
