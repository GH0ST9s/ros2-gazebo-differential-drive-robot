#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from robot_interfaces.msg import ObstacleStatus
from geometry_msgs.msg import Twist


class ObstacleAvoidanceDecision(Node):

    def __init__(self):
        super().__init__('obstacle_avoidance_decision')

        self.subscription = self.create_subscription(
            ObstacleStatus,
            '/obstacle_status',
            self.obstacle_callback,
            10
        )

        self.publisher = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        self.get_logger().info(
            'Obstacle avoidance decision node started.'
        )

    def obstacle_callback(self, msg):

        self.get_logger().info(
            f'Front: {msg.front} ({msg.front_distance:.2f} m) | '
            f'Left: {msg.left} ({msg.left_distance:.2f} m) | '
            f'Rear: {msg.rear} ({msg.rear_distance:.2f} m) | '
            f'Right: {msg.right} ({msg.right_distance:.2f} m)'
        )


def main(args=None):

    rclpy.init(args=args)

    node = ObstacleAvoidanceDecision()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()