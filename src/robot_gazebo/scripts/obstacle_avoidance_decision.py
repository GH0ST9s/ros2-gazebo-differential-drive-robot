#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import TwistStamped
from robot_interfaces.msg import ObstacleStatus


class ObstacleAvoidanceDecision(Node):

    def __init__(self):
        super().__init__('obstacle_avoidance_decision')

        self.declare_parameter('enable_movement', False)
        self.declare_parameter('linear_speed', 0.75)
        self.declare_parameter('turn_speed', 1.05)
        self.declare_parameter('sensor_timeout', 0.5)
        self.declare_parameter('minimum_turn_duration', 0.5)
        self.declare_parameter('max_turn_duration', 6.0)
        self.declare_parameter('front_clearance_distance', 2.8)
        self.declare_parameter('turn_cooldown', 0.5)
        self.declare_parameter('side_preference_margin', 0.25)

        self.enable_movement = bool(
            self.get_parameter('enable_movement').value
        )
        self.linear_speed = float(
            self.get_parameter('linear_speed').value
        )
        self.turn_speed = float(
            self.get_parameter('turn_speed').value
        )
        self.sensor_timeout = float(
            self.get_parameter('sensor_timeout').value
        )
        self.minimum_turn_duration = float(
            self.get_parameter('minimum_turn_duration').value
        )
        self.max_turn_duration = float(
            self.get_parameter('max_turn_duration').value
        )
        self.front_clearance_distance = float(
            self.get_parameter('front_clearance_distance').value
        )
        self.turn_cooldown = float(
            self.get_parameter('turn_cooldown').value
        )
        self.side_preference_margin = float(
            self.get_parameter('side_preference_margin').value
        )

        self.subscription = self.create_subscription(
            ObstacleStatus,
            '/obstacle_status',
            self.obstacle_callback,
            10
        )

        self.publisher = None
        if self.enable_movement:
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
        self.last_decision = None

        # Turning state
        self.turn_direction = None
        self.turn_start_time = None
        self.turn_abort_time = None

        self.timer = self.create_timer(
            0.1,
            self.control_loop
        )

        if self.enable_movement:
            self.get_logger().info(
                'Obstacle avoidance decision node started '
                f'(MOVEMENT ENABLED: linear={self.linear_speed:.2f} m/s, '
                f'turn={self.turn_speed:.2f} rad/s, '
                f'clearance={self.front_clearance_distance:.2f} m).'
            )
            if not self.get_parameter('use_sim_time').value:
                self.get_logger().warn(
                    'use_sim_time is False! For Gazebo, pass '
                    '--ros-args -p use_sim_time:=true.'
                )
        else:
            self.get_logger().info(
                'Obstacle avoidance decision node started '
                '(log-only mode; movement disabled).'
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

    def choose_turn_direction(self):

        left_clear = self.left_status == 'CLEAR'
        right_clear = self.right_status == 'CLEAR'

        # When both sides are clear, prefer the side with more open space.
        if left_clear and right_clear:
            if (
                self.right_distance
                > self.left_distance + self.side_preference_margin
            ):
                return 'right'
            return 'left'

        if left_clear:
            return 'left'

        if right_clear:
            return 'right'

        return None

    def decide_action(self):

        # SAFETY CHECK 1: Wait until the first sensor message arrives.
        if self.last_sensor_update is None:
            return 'WAIT FOR SENSOR DATA'

        # SAFETY CHECK 2: Stop if sensor data becomes stale or clock resets.
        now = self.get_clock().now()
        elapsed = (now - self.last_sensor_update).nanoseconds / 1e9

        if elapsed < 0.0 or elapsed > self.sensor_timeout:
            self.reset_turn_state()
            self.turn_abort_time = None
            return 'SENSOR TIMEOUT - STOP'

        # STATE 1: Continue an active turn.
        if self.turn_direction is not None:

            turn_elapsed = (now - self.turn_start_time).nanoseconds / 1e9

            # End the turn only after the minimum duration and enough front clearance.
            if (
                turn_elapsed >= self.minimum_turn_duration
                and self.front_status == 'CLEAR'
                and self.front_distance >= self.front_clearance_distance
            ):
                self.reset_turn_state()
                return 'MOVE FORWARD'

            # Safety cap: avoid spinning endlessly if boxed into a dead end.
            if turn_elapsed >= self.max_turn_duration:
                self.reset_turn_state()
                self.turn_abort_time = now
                return 'STOP'

            if self.turn_direction == 'left':
                return 'TURN LEFT'

            return 'TURN RIGHT'

        # STATE 2: No active turn.
        if self.front_status == 'CLEAR':
            self.turn_abort_time = None
            return 'MOVE FORWARD'

        # Pause briefly after an aborted turn to avoid rapid left/right oscillation.
        if self.turn_abort_time is not None:
            cooldown_elapsed = (now - self.turn_abort_time).nanoseconds / 1e9
            if 0.0 <= cooldown_elapsed < self.turn_cooldown:
                return 'STOP'
            self.turn_abort_time = None

        direction = self.choose_turn_direction()

        if direction == 'left':
            self.turn_direction = 'left'
            self.turn_start_time = now
            return 'TURN LEFT'

        if direction == 'right':
            self.turn_direction = 'right'
            self.turn_start_time = now
            return 'TURN RIGHT'

        # Fail safe when front, left, and right are all blocked or unknown.
        return 'STOP'

    def publish_velocity(self, decision):

        if not self.enable_movement or self.publisher is None:
            return

        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'base_link'

        if decision == 'MOVE FORWARD':
            cmd.twist.linear.x = self.linear_speed
            cmd.twist.angular.z = 0.0
        elif decision == 'TURN LEFT':
            cmd.twist.linear.x = 0.0
            cmd.twist.angular.z = self.turn_speed
        elif decision == 'TURN RIGHT':
            cmd.twist.linear.x = 0.0
            cmd.twist.angular.z = -self.turn_speed
        else:
            cmd.twist.linear.x = 0.0
            cmd.twist.angular.z = 0.0

        self.publisher.publish(cmd)

    def stop_robot(self):

        if not self.enable_movement or self.publisher is None:
            return

        if not rclpy.ok():
            return

        try:
            cmd = TwistStamped()
            cmd.header.stamp = self.get_clock().now().to_msg()
            cmd.header.frame_id = 'base_link'
            self.publisher.publish(cmd)
            self.get_logger().info('Published zero-velocity stop command.')
        except Exception:
            pass

    def control_loop(self):

        decision = self.decide_action()
        self.publish_velocity(decision)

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
        node.stop_robot()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
