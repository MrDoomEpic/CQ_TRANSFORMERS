"""Publish which application version runs on the car.

/car/status (std_msgs/String), every 2 s: "<version> | <app dir>", from the
CAR_APP_VERSION and CAR_APP_DIR environment variables set by car-launch.
Also keeps the launch alive when no subsystem package is installed.
"""
import os
import signal

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


class Status(Node):
    def __init__(self):
        super().__init__("car_status")
        self.pub = self.create_publisher(String, "/car/status", 1)
        version = os.environ.get("CAR_APP_VERSION", "unknown")
        app_dir = os.environ.get("CAR_APP_DIR", "unknown")
        self.text = f"{version} | {app_dir}"
        self.get_logger().info(f"application {self.text}")
        self.create_timer(2.0, self.publish)

    def publish(self):
        self.pub.publish(String(data=self.text))


def main():
    rclpy.init()
    node = Status()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # A second Ctrl-C (process group signals) must not abort the cleanup.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
