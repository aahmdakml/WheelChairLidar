#!/usr/bin/env python3
"""Shared scan injector and optional passive or active monitor for Gazebo trials."""
import json
import math
from collections import deque

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage

from estimator_health import EstimatorHealth
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger


class ScanSupervisor(Node):
    def __init__(self):
        super().__init__("ky123_scan_supervisor", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.mode = self.declare_parameter("mode", "F2").value
        if self.mode not in ("F0", "F1", "F2"):
            raise ValueError("Mode harus F0, F1, atau F2.")
        self.fault = self.declare_parameter("fault", "dropout").value
        if self.fault not in ("dropout", "delay-jitter", "quality"):
            raise ValueError("Jenis injeksi scan tidak valid.")
        self.warn_s = self.declare_parameter("warn_s", 0.45).value
        self.critical_s = self.declare_parameter("critical_s", 0.75).value
        if not 0 < self.warn_s < self.critical_s:
            raise ValueError("Batas freshness scan tidak valid.")
        self.monitor_imu = self.declare_parameter("monitor_imu", False).value
        self.monitor_navigation = self.declare_parameter("monitor_navigation", False).value
        self.navigation_error = None
        self.estimator = EstimatorHealth() if self.declare_parameter("monitor_estimator", False).value else None
        self.imu_status = None
        self.imu_ready = False
        self.command = Twist()
        self.command_time = None
        self.latest = None
        self.valid_ratio = None
        self.fault_start = None
        self.delayed = deque()
        self.delay_cycle = (80_000_000, 240_000_000, 480_000_000, 130_000_000)
        self.delay_index = 0
        if self.fault == "delay-jitter":
            self.create_timer(0.01, self.release_delayed)
        self.latched = False
        self.last_status = None
        self.scan = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
        self.previous_terminal = False
        if self.declare_parameter("rearm_trial", False).value:
            if self.mode != "F2" or self.fault != "dropout" or self.monitor_imu or self.monitor_navigation:
                raise ValueError("Rearm ini tersedia untuk F2 dengan pengawasan scan atau estimator.")
            self.create_subscription(Bool, "/batch/previous_goal_terminal", self.mark_terminal, 10)
            self.create_service(Trigger, "/batch/rearm_scan_guard", self.rearm)
        self.create_subscription(LaserScan, "/batch/raw_scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Bool, "/batch/inject_scan_dropout", self.on_fault, 10)
        if self.mode != "F0":
            self.state = self.create_publisher(String, "/batch/scan_supervisor", 10)
            self.create_timer(0.05, self.step)
            if self.monitor_navigation:
                self.create_subscription(String, "/batch/nav_fault_result", self.on_nav_result, 10)
            if self.estimator:
                self.create_subscription(Odometry, "/odom", self.on_odom, qos_profile_sensor_data)
                self.create_subscription(TFMessage, "/tf", self.on_tf, 100)
                self.create_subscription(PoseStamped, "/batch/goal",
                                         lambda _: self.estimator.arm_jump_check(), 10)
            if self.monitor_imu:
                self.create_subscription(String, "/imu/fusion_status", self.on_fusion, 10)
        if self.mode == "F2":
            self.output = self.create_publisher(Twist, "/cmd_vel", 10)
            self.create_subscription(Twist, "/batch/nav_cmd_vel", self.on_command, 10)

    def mark_terminal(self, msg):
        self.previous_terminal = msg.data

    def rearm(self, request, response):
        now = self.get_clock().now().nanoseconds
        fresh = self.latest is not None and 0 <= (now-self.latest)/1e9 < self.warn_s
        estimator = self.estimator.status(now) if self.estimator else None
        estimator_ready = estimator is None or (estimator["level"] == "normal"
                            and estimator["odom_age_s"] is not None and estimator["tf_age_s"] is not None)
        if self.latched and fresh and estimator_ready and self.fault_start is None and self.previous_terminal:
            self.latched, self.previous_terminal = False, False
            self.command, self.command_time = Twist(), None
            response.success, response.message = True, "Izin dipulihkan; menunggu goal baru."
        else:
            response.success, response.message = False, "Butuh latch, masukan navigasi pulih, dan goal lama terminal."
        return response

    def on_scan(self, msg):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if not msg.ranges:
            return
        if self.fault_start is not None:
            if self.fault == "dropout":
                return
            if self.fault == "delay-jitter":
                delay = self.delay_cycle[self.delay_index % len(self.delay_cycle)]
                self.delay_index += 1
                self.delayed.append((self.get_clock().now().nanoseconds + delay, stamp, msg))
                return
            self.degrade_ranges(msg, stamp)
        self.forward(msg, stamp)

    def release_delayed(self):
        now = self.get_clock().now().nanoseconds
        while self.delayed and self.delayed[0][0] <= now:
            _, stamp, msg = self.delayed.popleft()
            self.forward(msg, stamp)

    def degrade_ranges(self, msg, stamp):
        # Shift the mask per scan so quality is reduced around the full field of view.
        late = stamp - self.fault_start >= 1_100_000_000
        width, keep = (4, 1) if late else (5, 3)
        phase = stamp // 50_000_000
        msg.ranges = [value if (i + phase) % width < keep else math.inf
                      for i, value in enumerate(msg.ranges)]

    def forward(self, msg, stamp):
        if self.latest is not None and stamp <= self.latest:
            return
        self.latest = stamp
        if self.fault == "quality" and self.mode != "F0":
            self.valid_ratio = sum(math.isfinite(r) and msg.range_min <= r < msg.range_max
                                   for r in msg.ranges) / len(msg.ranges)
        self.scan.publish(msg)

    def on_nav_result(self, msg):
        result = json.loads(msg.data)
        if result["nav_status"] == 6:
            self.navigation_error = result["error_code"]

    def on_odom(self, msg):
        self.estimator.receive_odom(self.get_clock().now().nanoseconds, msg.pose.pose)

    def on_tf(self, msg):
        self.estimator.receive_tf(self.get_clock().now().nanoseconds, msg.transforms)

    def on_fusion(self, msg):
        self.imu_status = json.loads(msg.data)
        self.imu_ready |= len(self.imu_status['accepted']) == 3

    def on_command(self, msg):
        if all(map(math.isfinite, (msg.linear.x, msg.angular.z))):
            self.command, self.command_time = msg, self.get_clock().now().nanoseconds

    def on_fault(self, msg):
        if msg.data:
            self.fault_start = self.get_clock().now().nanoseconds
            self.delay_index = 0
        else:
            self.fault_start = None
            self.delayed.clear()

    def step(self):
        now = self.get_clock().now().nanoseconds
        age = (now - self.latest) / 1e9 if self.latest is not None else None
        quality_critical = self.valid_ratio is not None and self.valid_ratio < 0.35
        quality_warn = self.valid_ratio is not None and self.valid_ratio < 0.65
        imu_count = len(self.imu_status["accepted"]) if self.imu_ready else None
        imu_critical = imu_count is not None and imu_count < 2
        imu_warn = imu_count == 2
        estimator = self.estimator.status(now) if self.estimator else None
        estimator_level = estimator["level"] if estimator else None
        critical = ((age is not None and age >= self.critical_s) or quality_critical
                    or imu_critical or estimator_level == "critical" or self.navigation_error is not None)
        if critical and self.mode == "F2":
            self.latched = True
        if age is None or age < 0:
            status = "waiting"
        elif self.latched or critical:
            status = "critical"
        elif age >= self.warn_s or quality_warn or imu_warn or estimator_level == "warning":
            status = "warning"
        else:
            status = "normal"
        permit = status in ("normal", "warning")
        current = self.command_time is not None and 0 <= now - self.command_time <= 350_000_000
        result = self.command if permit and current else Twist()
        active = self.mode == "F2"
        if active:
            self.output.publish(result)
        self.state.publish(String(data=json.dumps({
            "stamp_ns": now, "state": status, "scan_age_s": age, "mode": self.mode,
            "permit": permit if active else None,
            "injecting": self.fault_start is not None, "fault": self.fault,
            "valid_ratio": self.valid_ratio,
            "estimator": estimator, "navigation_error": self.navigation_error,
            "imu_accepted_count": imu_count, "imu_warning": imu_warn,
            "imu_critical": imu_critical, "v_out": result.linear.x if active else None,
            "w_out": result.angular.z if active else None,
        })))
        if status != self.last_status:
            self.get_logger().info(f"{self.mode} {status} pada {now / 1e9:.3f} s; permit={permit if active else None}.")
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
