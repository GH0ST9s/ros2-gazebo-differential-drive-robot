#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from robot_interfaces.msg import ObstacleStatus


class DirectionalObstacleDetector(Node):

    def __init__(self):
        super().__init__('directional_obstacle_detector')

        self.declare_parameter('front_threshold', 2.5)
        self.declare_parameter('side_threshold', 1.6)
        self.declare_parameter('front_angle_deg', 30.0)

        self.front_threshold = float(
            self.get_parameter('front_threshold').value
        )
        self.side_threshold = float(
            self.get_parameter('side_threshold').value
        )
        self.front_angle_deg = float(
            self.get_parameter('front_angle_deg').value
        )
        self.front_angle = math.radians(self.front_angle_deg)

        self.publisher = self.create_publisher(
            ObstacleStatus,
            '/obstacle_status',
            10
        )

        self.previous_status = {}

        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            rclpy.qos.qos_profile_sensor_data
        )

        self.get_logger().info(
            'Directional obstacle detector started '
            f'(front_threshold={self.front_threshold:.2f} m, '
            f'side_threshold={self.side_threshold:.2f} m, '
            f'front_angle=+/-{self.front_angle_deg:.0f} deg).'
        )

    
    def scan_callback(self, msg):

        sectors = {
            'front': [],
            'left': [],
            'rear': [],
            'right': []
        }

        status_msg = ObstacleStatus()

        for i, distance in enumerate(msg.ranges):

            angle = msg.angle_min + i * msg.angle_increment

            # Ignore invalid readings.
            if math.isnan(distance) or distance == -float('inf'):
                continue

            # Positive infinity means no return within the sensor range.
            if distance == float('inf'):
                distance = msg.range_max

            # Discard readings outside the valid measurement range.
            if not (msg.range_min <= distance <= msg.range_max):
                continue

            if -self.front_angle <= angle <= self.front_angle:
                sectors['front'].append(distance)

            elif self.front_angle < angle <= math.radians(135):
                sectors['left'].append(distance)

            elif angle > math.radians(135) or angle < -math.radians(135):
                sectors['rear'].append(distance)

            elif -math.radians(135) <= angle < -self.front_angle:
                sectors['right'].append(distance)

        for direction, distances in sectors.items():

            sector_threshold = (
                self.front_threshold
                if direction == 'front'
                else self.side_threshold
            )

            if distances:

                minimum_distance = min(distances)

                if minimum_distance <= sector_threshold:
                    current_status = 'OBSTACLE DETECTED'
                else:
                    current_status = 'CLEAR'

                message = (
                    f'{direction.upper()}: {current_status} '
                    f'({minimum_distance:.2f} m)'
                )

            else:
                current_status = 'NO OBJECT DETECTED'
                minimum_distance = float('inf')
                message = f'{direction.upper()}: {current_status}'

            setattr(status_msg, direction, current_status)

            setattr(
                status_msg,
                f'{direction}_distance',
                minimum_distance
            )

            previous = self.previous_status.get(direction)

            if current_status != previous:
                self.get_logger().info(message)
                self.previous_status[direction] = current_status

        self.publisher.publish(status_msg)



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
