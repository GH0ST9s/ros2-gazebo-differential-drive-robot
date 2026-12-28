#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from robot_interfaces.msg import ObstacleStatus


class ObstacleAvoidanceDecision(Node):

    def __init__(self):
        super().__init__('obstacle_avoidance_decision')

        self.subscription = self.create_subscription(
            ObstacleStatus,
            '/obstacle_status',
            self.obstacle_callback,
            10
        )

        # Velocity publishing is intentionally disabled during Stage 4
        # so we can verify decision logic safely via logs only.

        self.front_status = 'NO OBJECT DETECTED'
        self.left_status = 'NO OBJECT DETECTED'
        self.rear_status = 'NO OBJECT DETECTED'
        self.right_status = 'NO OBJECT DETECTED'

        self.front_distance = float('inf')
        self.left_distance = float('inf')
        self.rear_distance = float('inf')
        self.right_distance = float('inf')

        self.last_sensor_update = None
        self.last_decision = None

        # Turning state
        self.turn_direction = None
        self.turn_start_time = None

        # Decision parameters
        self.sensor_timeout = 0.5
        self.minimum_turn_duration = 1.0
        self.front_clearance_distance = 2.3

        self.timer = self.create_timer(
            0.1,
            self.control_loop
        )

        self.get_logger().info(
            'Obstacle avoidance decision node started (log-only mode; movement disabled).'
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

        self.last_sensor_update = self.get_clock().now()

    def reset_turn_state(self):
        self.turn_direction = None
        self.turn_start_time = None

    def decide_action(self):

        # SAFETY CHECK 1: Wait until the first sensor message arrives.
        if self.last_sensor_update is None:
            return 'WAIT FOR SENSOR DATA'

        # SAFETY CHECK 2: Stop if sensor data becomes stale or clock resets.
        now = self.get_clock().now()
        elapsed = (now - self.last_sensor_update).nanoseconds / 1e9

        if elapsed < 0.0 or elapsed > self.sensor_timeout:
            self.reset_turn_state()
            return 'SENSOR TIMEOUT - STOP'

        # STATE 1: Continue an active turn.
        if self.turn_direction is not None:

            # Stop turning if the selected side becomes blocked.
            if self.turn_direction == 'left' and self.left_status != 'CLEAR':
                self.reset_turn_state()
                return 'STOP'

            if self.turn_direction == 'right' and self.right_status != 'CLEAR':
                self.reset_turn_state()
                return 'STOP'

            turn_elapsed = (now - self.turn_start_time).nanoseconds / 1e9

            # End the turn only after the minimum duration and enough front clearance.
            if (
                turn_elapsed >= self.minimum_turn_duration
                and self.front_status == 'CLEAR'
                and self.front_distance >= self.front_clearance_distance
            ):
                self.reset_turn_state()
                return 'MOVE FORWARD'

            if self.turn_direction == 'left':
                return 'TURN LEFT'

            return 'TURN RIGHT'

        # STATE 2: No active turn.
        if self.front_status == 'CLEAR':
            return 'MOVE FORWARD'

        if self.left_status == 'CLEAR':
            self.turn_direction = 'left'
            self.turn_start_time = now
            return 'TURN LEFT'

        if self.right_status == 'CLEAR':
            self.turn_direction = 'right'
            self.turn_start_time = now
            return 'TURN RIGHT'

        # Fail safe when front, left, and right are all blocked or unknown.
        return 'STOP'

    def control_loop(self):

        decision = self.decide_action()

        if decision != self.last_decision:
            details = (
                f'Front: {self.front_status} ({self.front_distance:.2f} m) | '
                f'Left: {self.left_status} ({self.left_distance:.2f} m) | '
                f'Right: {self.right_status} ({self.right_distance:.2f} m) | '
                f'Rear: {self.rear_status} ({self.rear_distance:.2f} m)'
            )

            if decision == 'SENSOR TIMEOUT - STOP':
                self.get_logger().warn(f'Decision: {decision} | {details}')
            else:
                self.get_logger().info(f'Decision: {decision} | {details}')

            self.last_decision = decision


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
