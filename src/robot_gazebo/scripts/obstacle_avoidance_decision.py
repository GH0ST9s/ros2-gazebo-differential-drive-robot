#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from robot_interfaces.msg import ObstacleStatus
from geometry_msgs.msg import TwistStamped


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
            TwistStamped,
            '/diff_drive_base_controller/cmd_vel',
            10
        )
        
        self.front_status = 'NO OBJECT DETECTED'
        self.left_status = 'NO OBJECT DETECTED'
        self.rear_status = 'NO OBJECT DETECTED'
        self.right_status = 'NO OBJECT DETECTED'

        self.front_distance = float('inf')
        self.left_distance = float('inf')
        self.rear_distance = float('inf')
        self.right_distance = float('inf')

        self.last_sensor_update = None
        
        self.timer = self.create_timer(
            0.1,
            self.control_loop
        )

        self.get_logger().info(
            'Obstacle avoidance decision node started.'
        )

    def obstacle_callback(self, msg):

        self.front_status = msg.front
        self.left_status = msg.left
        self.rear_status = msg.rear
        self.right_status = msg.right

        self.front_distance = msg.front_distance
        self.left_distance = msg.left_distance
        self.rear_distance = msg.rear_distance
        self.right_distance = msg.right_distance

        self.get_logger().info(
            f'Front: {self.front_status} ({self.front_distance:.2f} m) | '
            f'Left: {self.left_status} ({self.left_distance:.2f} m) | '
            f'Rear: {self.rear_status} ({self.rear_distance:.2f} m) | '
            f'Right: {self.right_status} ({self.right_distance:.2f} m)'
        )
        
        self.last_sensor_update = self.get_clock().now()
        
    def control_loop(self):

        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        if self.last_sensor_update is None:
            self.publisher.publish(cmd)
            return

        elapsed = (
            self.get_clock().now() - self.last_sensor_update
        ).nanoseconds / 1e9

        if elapsed > 0.5:
            self.get_logger().warn(
                'Sensor data timeout! Stopping robot.'
            )
            self.publisher.publish(cmd)
            return
        
        if self.front_status == 'CLEAR':

            cmd.twist.linear.x = 0.3
            cmd.twist.angular.z = 0.0

        elif self.left_status == 'CLEAR':

            cmd.twist.linear.x = 0.0
            cmd.twist.angular.z = 0.5

        elif self.right_status == 'CLEAR':

            cmd.twist.linear.x = 0.0
            cmd.twist.angular.z = -0.5

        elif self.rear_status == 'CLEAR':

            cmd.twist.linear.x = -0.2
            cmd.twist.angular.z = 0.0

        else:

            cmd.twist.linear.x = 0.0
            cmd.twist.angular.z = 0.0

        self.publisher.publish(cmd)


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