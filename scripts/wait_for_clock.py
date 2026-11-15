
#!/usr/bin/env python3

import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from rosgraph_msgs.msg import Clock


class WaitForClock(Node):

    def __init__(self):
        super().__init__('wait_for_clock')

        self.last_time = None
        self.clock_started = False

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT
        )

        self.subscription = self.create_subscription(
            Clock,
            '/clock',
            self.clock_callback,
            qos
        )

        self.get_logger().info(
            'Waiting for Gazebo simulation time to advance...'
        )

    def clock_callback(self, msg):

        current_time = (
            msg.clock.sec * 1_000_000_000
            + msg.clock.nanosec
        )

        if self.last_time is not None:

            if current_time > self.last_time:
                self.clock_started = True

                self.get_logger().info(
                    'Gazebo simulation clock is advancing!'
                )

        self.last_time = current_time


def main():

    rclpy.init()

    node = WaitForClock()

    try:
        while rclpy.ok() and not node.clock_started:
            rclpy.spin_once(node, timeout_sec=0.5)

    except KeyboardInterrupt:
        pass

    finally:
        success = node.clock_started
        node.destroy_node()
        rclpy.shutdown()

    if not success:
        sys.exit(1)


if __name__ == '__main__':
    main()

