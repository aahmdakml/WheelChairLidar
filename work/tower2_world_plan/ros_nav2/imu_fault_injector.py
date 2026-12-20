#!/usr/bin/env python3
"""Simulator-only IMU 1 channel loss or gyro Z bias. Preserve sensor stamps."""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool


class ImuFaultInjector(Node):
    def __init__(self):
        super().__init__("ky123_imu_injector")
        self.fault = self.declare_parameter("fault", "imu-loss").value
        self.bias = self.declare_parameter("bias_rad_s", 0.0).value
        if self.fault not in ("imu-loss", "imu-bias"):
            raise ValueError("Jenis injeksi IMU tidak valid.")
        self.active = False
        self.output = self.create_publisher(Imu, "/imu_1/raw", qos_profile_sensor_data)
        self.create_subscription(Bool, "/batch/inject_imu_fault", self.set_active, 10)
        self.create_subscription(Imu, "/batch/imu_1_pristine", self.forward, qos_profile_sensor_data)

    def set_active(self, msg):
        self.active = msg.data

    def forward(self, msg):
        if self.active:
            if self.fault == "imu-loss":
                return
            msg.angular_velocity.z += self.bias
        self.output.publish(msg)


def main():
    rclpy.init()
    node = ImuFaultInjector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
