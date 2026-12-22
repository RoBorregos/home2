#!/usr/bin/env python3
"""Republishes a topic at a lower rate without deserializing it: topic_throttle.py <input> <output> <type> <rate>."""

import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message


class RateGate:
    """Lets messages through at an average rate, without drifting from the target period."""

    def __init__(self, rate: float):
        self.period = 1.0 / rate
        self.next_time = None

    def ready(self, now: float) -> bool:
        if self.next_time is not None and now < self.next_time:
            return False
        # After a gap start again from now instead of catching up with a burst
        late = self.next_time is None or now - self.next_time > self.period
        self.next_time = (now if late else self.next_time) + self.period
        return True


class TopicThrottle(Node):
    def __init__(self, source: str, target: str, type_name: str, rate: float):
        super().__init__("bag_throttle" + target.replace("/", "_"))
        self.gate = RateGate(rate)
        msg_type = get_message(type_name)
        self.publisher = self.create_publisher(msg_type, target, 10)
        self.create_subscription(
            msg_type, source, self._on_message, qos_profile_sensor_data, raw=True
        )

    def _on_message(self, data: bytes):
        if self.gate.ready(time.monotonic()):
            self.publisher.publish(data)


def main():
    source, target, type_name, rate = sys.argv[1:5]
    rclpy.init()
    node = TopicThrottle(source, target, type_name, float(rate))
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
