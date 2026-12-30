#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from robot_interfaces.msg import ObstacleStatus


STATUS_OBSTACLE = 'OBSTACLE'
STATUS_CLEAR = 'CLEAR'
STATUS_UNKNOWN = 'UNKNOWN'


class DirectionalObstacleDetector(Node):

    def __init__(self, **kwargs):
        super().__init__('directional_obstacle_detector', **kwargs)

        # Transform LiDAR scans from lidar_link (x=-0.15 m, y=0.0 m) into base_link
        # so all sector distances are measured symmetrically from the rotation pivot.
        # Around base_link: display tip sweeps 1.584 m; rear corners sweep 1.377 m.
        self.declare_parameter('front_threshold', 2.75)
        self.declare_parameter('side_threshold', 1.85)
        self.declare_parameter('front_angle_deg', 30.0)
        self.declare_parameter('lidar_offset_x', -0.15)
        self.declare_parameter('lidar_offset_y', 0.0)

        self.front_threshold = float(
            self.get_parameter('front_threshold').value
        )
        self.side_threshold = float(
            self.get_parameter('side_threshold').value
        )
        self.front_angle_deg = float(
            self.get_parameter('front_angle_deg').value
        )
        self.lidar_offset_x = float(
            self.get_parameter('lidar_offset_x').value
        )
        self.lidar_offset_y = float(
            self.get_parameter('lidar_offset_y').value
        )

        self._validate_parameters()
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
            f'(base_link frame, lidar_offset=({self.lidar_offset_x:.2f}, '
            f'{self.lidar_offset_y:.2f}) m, '
            f'front_threshold={self.front_threshold:.2f} m, '
            f'side_threshold={self.side_threshold:.2f} m, '
            f'front_angle=+/-{self.front_angle_deg:.0f} deg).'
        )

    def _validate_parameters(self):
        if not math.isfinite(self.front_threshold) or self.front_threshold <= 0.0:
            raise ValueError(
                f'Invalid front_threshold ({self.front_threshold}): must be a finite number > 0.'
            )

        if not math.isfinite(self.side_threshold) or self.side_threshold <= 0.0:
            raise ValueError(
                f'Invalid side_threshold ({self.side_threshold}): must be a finite number > 0.'
            )

        if not math.isfinite(self.front_angle_deg) or not (0.0 < self.front_angle_deg < 135.0):
            raise ValueError(
                f'Invalid front_angle_deg ({self.front_angle_deg}): must be between 0 and 135 degrees.'
            )

        if not math.isfinite(self.lidar_offset_x) or not math.isfinite(self.lidar_offset_y):
            raise ValueError(
                f'Invalid lidar offset ({self.lidar_offset_x}, {self.lidar_offset_y}): '
                'offsets must be finite numbers.'
            )

    def classify_scan(self, msg):

        sectors = {
            'front': [],
            'left': [],
            'rear': [],
            'right': []
        }

        status_msg = ObstacleStatus()

        scan_metadata_valid = (
            bool(msg.ranges)
            and math.isfinite(msg.range_min)
            and math.isfinite(msg.range_max)
            and msg.range_min >= 0.0
            and msg.range_min < msg.range_max
            and math.isfinite(msg.angle_min)
            and math.isfinite(msg.angle_increment)
            and msg.angle_increment != 0.0
        )

        if scan_metadata_valid:
            rear_boundary = math.radians(135.0)

            for i, distance in enumerate(msg.ranges):
                # Ignore NaN and negative infinity readings.
                if math.isnan(distance) or distance == -float('inf'):
                    continue

                # Positive infinity means no return within sensor range.
                if distance == float('inf'):
                    distance = msg.range_max

                # Discard readings outside the valid sensor range.
                if not (msg.range_min <= distance <= msg.range_max):
                    continue

                raw_angle = msg.angle_min + i * msg.angle_increment
                x_base = distance * math.cos(raw_angle) + self.lidar_offset_x
                y_base = distance * math.sin(raw_angle) + self.lidar_offset_y
                base_distance = math.hypot(x_base, y_base)
                angle = math.atan2(y_base, x_base)

                if -self.front_angle <= angle <= self.front_angle:
                    sectors['front'].append(base_distance)
                elif self.front_angle < angle <= rear_boundary:
                    sectors['left'].append(base_distance)
                elif angle > rear_boundary or angle < -rear_boundary:
                    sectors['rear'].append(base_distance)
                elif -rear_boundary <= angle < -self.front_angle:
                    sectors['right'].append(base_distance)

        for direction, distances in sectors.items():
            sector_threshold = (
                self.front_threshold
                if direction == 'front'
                else self.side_threshold
            )

            if distances:
                minimum_distance = float(min(distances))
                if minimum_distance <= sector_threshold:
                    current_status = STATUS_OBSTACLE
                else:
                    current_status = STATUS_CLEAR
            else:
                current_status = STATUS_UNKNOWN
                minimum_distance = float('nan')

            setattr(status_msg, direction, current_status)
            setattr(status_msg, f'{direction}_distance', minimum_distance)

        return status_msg

    def scan_callback(self, msg):

        status_msg = self.classify_scan(msg)

        for direction in ('front', 'left', 'rear', 'right'):
            current_status = getattr(status_msg, direction)
            minimum_distance = getattr(status_msg, f'{direction}_distance')
            previous = self.previous_status.get(direction)

            if current_status != previous:
                if math.isfinite(minimum_distance):
                    message = (
                        f'{direction.upper()}: {current_status} '
                        f'({minimum_distance:.2f} m)'
                    )
                else:
                    message = f'{direction.upper()}: {current_status}'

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
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

