#!/usr/bin/env python3
"""Simulator command fault relay and independent, age-based motion guard."""
import json
import math
import sys

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Bool, String


def use_sim_time():
    return [Parameter("use_sim_time", value=True)]


class FaultRelay(Node):
    def __init__(self):
        super().__init__("ky123_command_fault_relay", parameter_overrides=use_sim_time())
        self.fault = self.declare_parameter("fault", "node-hang").value
        self.repeat = False
        self.latest = None
        self.output = self.create_publisher(TwistStamped, "/batch/stamped_cmd", 10)
        self.create_subscription(Twist, "/batch/controller_cmd", self.receive, 10)
        self.create_subscription(Bool, "/batch/inject_command_fault", self.activate, 10)
        self.create_timer(0.05, self.republish)

    def activate(self, msg):
        self.repeat = msg.data and self.fault == "command-stale"

    def receive(self, msg):
        if self.repeat:
            return
        stamped = TwistStamped()
        stamped.header.stamp = self.get_clock().now().to_msg()
        stamped.twist = msg
        self.latest = stamped
        self.output.publish(stamped)

    def republish(self):
        if self.repeat and self.latest is not None:
            self.output.publish(self.latest)


class MotionGuard(Node):
    def __init__(self):
        super().__init__("ky123_motion_guard", parameter_overrides=use_sim_time())
        self.mode = self.declare_parameter("mode", "F0").value
        self.deadman_s = float(self.declare_parameter("deadman_s", .35).value)
        self.critical_s = float(self.declare_parameter("critical_s", .60).value)
        if self.mode not in ("F0", "F1", "F2") or not 0 < self.deadman_s < self.critical_s:
            raise ValueError("Mode atau ambang watchdog tidak valid.")
        self.active = False
        self.latched = False
        self.latched_reason = None
        self.task_at = None
        self.command_stamp = None
        self.command = Twist()
        self.output = self.create_publisher(Twist, "/cmd_vel", 10)
        if self.mode != "F0":
            self.status = self.create_publisher(String, "/batch/command_guard", 10)
            self.create_subscription(Twist, "/batch/controller_cmd", self.observe_task, 10)
        self.create_subscription(Bool, "/batch/drive_trial_active", self.set_active, 10)
        self.create_subscription(TwistStamped, "/batch/stamped_cmd", self.receive, 10)
        if self.mode != "F0":
            self.create_timer(.05, self.step)

    def set_active(self, msg):
        self.active = msg.data

    def observe_task(self, msg):
        # Here a new controller output proves completion of a control cycle.
        self.task_at = self.get_clock().now().nanoseconds

    def receive(self, msg):
        if self.mode != "F2":
            self.output.publish(msg.twist)
        stamp = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        now = self.get_clock().now().nanoseconds
        if (now >= stamp and (self.command_stamp is None or stamp > self.command_stamp)
                and all(map(math.isfinite, (msg.twist.linear.x, msg.twist.angular.z)))):
            self.command_stamp, self.command = stamp, msg.twist

    def step(self):
        now = self.get_clock().now().nanoseconds
        age = lambda stamp: (now-stamp)/1e9 if stamp is not None else None
        task_age, command_age = age(self.task_at), age(self.command_stamp)
        reason = None
        if self.active and task_age is not None and command_age is not None:
            if task_age >= self.critical_s:
                reason = "controller_task_stale"
            elif command_age >= self.critical_s:
                reason = "command_stale"
        is_active = self.mode == "F2"
        if reason and is_active and not self.latched:
            self.latched, self.latched_reason = True, reason
        permit = self.active and not self.latched and not reason
        fresh = command_age is not None and 0 <= command_age <= self.deadman_s
        result = self.command if permit and fresh else Twist()
        if is_active:
            self.output.publish(result)
        self.status.publish(String(data=json.dumps({
            "stamp_ns": now, "state": "critical" if reason or self.latched else
                "warning" if self.active and command_age is not None and not fresh else "normal",
            "reason": self.latched_reason or reason,
            "active": self.active, "task_age_s": task_age, "command_age_s": command_age,
            "permit": permit if is_active else None, "deadman_fresh": fresh,
        })))


def main():
    component, *args = sys.argv[1:]
    rclpy.init(args=[sys.argv[0], *args])
    node = {"relay": FaultRelay, "guard": MotionGuard}[component]()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
