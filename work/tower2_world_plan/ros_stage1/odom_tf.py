#!/usr/bin/env python3
"""Publish one continuous odom estimate and its TF for the active trial mode."""

import math

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import SetBool
from tf2_ros import TransformBroadcaster


WHEEL_RADIUS = 0.16
WHEEL_SEPARATION = 0.59
WHEEL_STALE_NS = 500_000_000
COMMAND_STALE_NS = 1_500_000_000


class OdomTf(Node):
    def __init__(self):
        super().__init__("ky123_odom_tf")
        self.encoder_enabled = True
        self.x = self.y = self.yaw = 0.0
        self.previous_ns = None
        self.wheels = None
        self.command = None
        self.broadcaster = TransformBroadcaster(self)
        self.odom = self.create_publisher(Odometry, "/odom", 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.mode = self.create_publisher(Bool, "/odom/encoder_enabled", qos)
        self.create_service(SetBool, "/odom/set_encoder", self.set_mode)
        self.create_subscription(JointState, "/wheel_states", self.on_wheels, qos_profile_sensor_data)
        self.create_subscription(Twist, "/cmd_vel_observed", self.on_command, 10)
        self.create_timer(0.05, self.update)
        self.mode.publish(Bool(data=True))

    def set_mode(self, request, response):
        self.encoder_enabled = request.data
        self.previous_ns = None
        self.mode.publish(Bool(data=self.encoder_enabled))
        response.success = True
        response.message = "wheel_joints" if self.encoder_enabled else "open_loop_cmd_vel"
        return response

    def on_wheels(self, msg):
        velocities = dict(zip(msg.name, msg.velocity))
        left = velocities.get("left_drive_joint")
        right = velocities.get("right_drive_joint")
        if left is None or right is None or not all(map(math.isfinite, (left, right))):
            return
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        self.wheels = (stamp, WHEEL_RADIUS * (right + left) / 2,
                       WHEEL_RADIUS * (right - left) / WHEEL_SEPARATION)

    def on_command(self, msg):
        if all(map(math.isfinite, (msg.linear.x, msg.angular.z))):
            self.command = (self.get_clock().now().nanoseconds, msg.linear.x, msg.angular.z)

    def update(self):
        now = self.get_clock().now()
        ns = now.nanoseconds
        if ns == 0:
            return
        previous = self.previous_ns
        self.previous_ns = ns
        if previous is not None and ns < previous:
            self.x = self.y = self.yaw = 0.0
            self.wheels = self.command = None
        dt = (ns - previous) * 1e-9 if previous is not None else 0.0
        reading = self.wheels if self.encoder_enabled else self.command
        linear = angular = 0.0
        timeout = WHEEL_STALE_NS if self.encoder_enabled else COMMAND_STALE_NS
        if reading is not None and 0 <= ns - reading[0] <= timeout:
            _, linear, angular = reading
        if 0 < dt <= 0.5:
            turn = angular * dt
            distance = linear * dt
            if abs(turn) > 1e-9:
                distance *= 2 * math.sin(turn / 2) / turn
            self.x += distance * math.cos(self.yaw + turn / 2)
            self.y += distance * math.sin(self.yaw + turn / 2)
            self.yaw = math.remainder(self.yaw + turn, 2 * math.pi)

        msg = Odometry()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = "odom"
        msg.child_frame_id = "base_link"
        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.orientation.z = math.sin(self.yaw / 2)
        msg.pose.pose.orientation.w = math.cos(self.yaw / 2)
        msg.twist.twist.linear.x = linear
        msg.twist.twist.angular.z = angular
        self.odom.publish(msg)
        transform = TransformStamped()
        transform.header = msg.header
        transform.child_frame_id = msg.child_frame_id
        transform.transform.translation.x = self.x
        transform.transform.translation.y = self.y
        transform.transform.rotation = msg.pose.pose.orientation
        self.broadcaster.sendTransform(transform)


def main():
    rclpy.init()
    node = OdomTf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
