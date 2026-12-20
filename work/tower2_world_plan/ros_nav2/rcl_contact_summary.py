#!/usr/bin/env python3
"""Record cumulative native Gazebo collision-pair counts without raw contact-force traffic."""
import json
from threading import Lock

from gz.msgs.contacts_pb2 import Contacts
from gz.transport import Node as GzNode
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String


class ContactSummary(Node):
    def __init__(self):
        super().__init__("ky123_rcl_contact_summary",
                         parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.native = GzNode()
        self.lock = Lock()
        self.counts = {}
        self.source_messages = 0
        self.output = self.create_publisher(String, "/batch/contact_summary", 10)
        self.native.subscribe(Contacts, "/wheelchair/rcl_contacts", self.receive)
        self.create_timer(.20, self.report)

    def receive(self, msg):
        with self.lock:
            self.source_messages += 1
            for contact in msg.contact:
                if not contact.HasField("collision1") or not contact.HasField("collision2"):
                    continue
                key = tuple(sorted((contact.collision1.name,contact.collision2.name)))
                self.counts[key] = self.counts.get(key,0)+1

    def report(self):
        with self.lock:
            count = self.source_messages
            pairs = [{"names":pair,"count":total} for pair,total in self.counts.items()]
        self.output.publish(String(data=json.dumps({
            "stamp_ns": self.get_clock().now().nanoseconds,
            "native_messages": count, "pairs": pairs,
        })))


def main():
    rclpy.init()
    node = ContactSummary()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
