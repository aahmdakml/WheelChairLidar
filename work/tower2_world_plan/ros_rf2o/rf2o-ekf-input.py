#!/usr/bin/env python3
"""Assign provisional pose noise to RF2O without altering the baseline topic."""
import math
import signal

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stopping = False

    def request_stop(_signum, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGTERM, request_stop)
    node = rclpy.create_node("ky123_rf2o_ekf_input")
    publisher = node.create_publisher(Odometry, "/odom_rf2o/ekf_input", 10)

    def forward(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if not all(map(math.isfinite, (p.x, p.y, q.x, q.y, q.z, q.w))) or not math.isclose(
            math.hypot(q.x, q.y, q.z, q.w), 1, abs_tol=0.001
        ):
            return
        covariance = [0.0] * 36
        for axis, variance in enumerate((0.15**2, 0.15**2, 1e3, 1e3, 1e3, math.radians(5)**2)):
            covariance[axis * 7] = variance
        msg.pose.covariance = covariance
        publisher.publish(msg)

    node.create_subscription(Odometry, "/odom_rf2o", forward, qos_profile_sensor_data)
    try:
        while not stopping and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
