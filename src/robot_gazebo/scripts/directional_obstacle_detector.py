#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class DirectionalObstacleDetector(Node):

    def __init__(self):
        super().__init__('directional_obstacle_detector')

        self.threshold = 2.0

        self.previous_status = {}

        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            rclpy.qos.qos_profile_sensor_data
        )

        self.get_logger().info(
            'Directional obstacle detector started.'
        )

    def scan_callback(self, msg):

        sectors = {
            'front': [],
            'left': [],
            'rear': [],
            'right': []
        }

        for i, distance in enumerate(msg.ranges):

            angle = msg.angle_min + i * msg.angle_increment

            if not math.isfinite(distance):
                continue

            if not (msg.range_min <= distance <= msg.range_max):
                continue

            if -math.radians(45) <= angle <= math.radians(45):
                sectors['front'].append(distance)

            elif math.radians(45) < angle <= math.radians(135):
                sectors['left'].append(distance)

            elif angle > math.radians(135) or angle < -math.radians(135):
                sectors['rear'].append(distance)

            elif -math.radians(135) <= angle < -math.radians(45):
                sectors['right'].append(distance)

        for direction, distances in sectors.items():

            if distances:

                minimum_distance = min(distances)

                if minimum_distance <= self.threshold:
                    current_status = 'OBSTACLE DETECTED'
                else:
                    current_status = 'CLEAR'

                message = (
                    f'{direction.upper()}: {current_status} '
                    f'({minimum_distance:.2f} m)'
                )

            else:
                current_status = 'NO OBJECT DETECTED'
                message = f'{direction.upper()}: {current_status}'

            previous = self.previous_status.get(direction)

            if current_status != previous:

                self.get_logger().info(message)

                self.previous_status[direction] = current_status


def main(args=None):

    rclpy.init(args=args)

    node = DirectionalObstacleDetector()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
