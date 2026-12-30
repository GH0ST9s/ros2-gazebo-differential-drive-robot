#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from geometry_msgs.msg import TwistStamped
from robot_interfaces.msg import ObstacleStatus


STATUS_OBSTACLE = 'OBSTACLE'
STATUS_CLEAR = 'CLEAR'
STATUS_UNKNOWN = 'UNKNOWN'
VALID_STATUSES = {STATUS_OBSTACLE, STATUS_CLEAR, STATUS_UNKNOWN}


class ObstacleAvoidanceDecision(Node):

    def __init__(self, **kwargs):
        super().__init__('obstacle_avoidance_decision', **kwargs)

        self.declare_parameter('enable_movement', False)
        self.declare_parameter('linear_speed', 0.75)
        self.declare_parameter('turn_speed', 1.05)
        self.declare_parameter('reverse_speed', -0.50)
        self.declare_parameter('sensor_timeout', 0.5)
        self.declare_parameter('minimum_turn_duration', 0.5)
        self.declare_parameter('max_turn_duration', 6.0)
        self.declare_parameter('front_clearance_distance', 3.05)
        self.declare_parameter('min_turn_side_clearance', 2.0)
        self.declare_parameter('turn_side_abort_distance', 1.85)
        self.declare_parameter('min_turn_body_clearance', 1.60)
        self.declare_parameter('rear_safety_distance', 2.05)
        self.declare_parameter('reverse_exit_side_clearance', 2.0)
        self.declare_parameter('minimum_reverse_duration', 1.5)
        self.declare_parameter('max_reverse_duration', 5.0)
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
        self.reverse_speed = float(
            self.get_parameter('reverse_speed').value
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
        self.min_turn_side_clearance = float(
            self.get_parameter('min_turn_side_clearance').value
        )
        self.turn_side_abort_distance = float(
            self.get_parameter('turn_side_abort_distance').value
        )
        self.min_turn_body_clearance = float(
            self.get_parameter('min_turn_body_clearance').value
        )
        self.rear_safety_distance = float(
            self.get_parameter('rear_safety_distance').value
        )
        self.reverse_exit_side_clearance = float(
            self.get_parameter('reverse_exit_side_clearance').value
        )
        self.minimum_reverse_duration = float(
            self.get_parameter('minimum_reverse_duration').value
        )
        self.max_reverse_duration = float(
            self.get_parameter('max_reverse_duration').value
        )
        self.turn_cooldown = float(
            self.get_parameter('turn_cooldown').value
        )
        self.side_preference_margin = float(
            self.get_parameter('side_preference_margin').value
        )

        self._validate_parameters()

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

        self.front_status = STATUS_UNKNOWN
        self.left_status = STATUS_UNKNOWN
        self.rear_status = STATUS_UNKNOWN
        self.right_status = STATUS_UNKNOWN

        self.front_distance = float('nan')
        self.left_distance = float('nan')
        self.rear_distance = float('nan')
        self.right_distance = float('nan')

        self.last_sensor_update = None
        self.last_decision = None

        # Turning and reverse-recovery state
        self.turn_direction = None
        self.turn_start_time = None
        self.turn_abort_time = None
        self.reversing = False
        self.reverse_start_time = None
        self.reverse_exhausted = False

        self.timer = self.create_timer(
            0.1,
            self.control_loop
        )

        if self.enable_movement:
            self.get_logger().info(
                'Obstacle avoidance decision node started '
                f'(MOVEMENT ENABLED: linear={self.linear_speed:.2f} m/s, '
                f'reverse={self.reverse_speed:.2f} m/s, '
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

    def _validate_parameters(self):
        positive_params = {
            'linear_speed': self.linear_speed,
            'turn_speed': self.turn_speed,
            'sensor_timeout': self.sensor_timeout,
            'minimum_turn_duration': self.minimum_turn_duration,
            'max_turn_duration': self.max_turn_duration,
            'front_clearance_distance': self.front_clearance_distance,
            'min_turn_side_clearance': self.min_turn_side_clearance,
            'turn_side_abort_distance': self.turn_side_abort_distance,
            'min_turn_body_clearance': self.min_turn_body_clearance,
            'rear_safety_distance': self.rear_safety_distance,
            'reverse_exit_side_clearance': self.reverse_exit_side_clearance,
            'minimum_reverse_duration': self.minimum_reverse_duration,
            'max_reverse_duration': self.max_reverse_duration,
        }
        for name, value in positive_params.items():
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(
                    f'Invalid {name} ({value}): must be a finite number > 0.'
                )

        if not math.isfinite(self.reverse_speed) or self.reverse_speed >= 0.0:
            raise ValueError(
                f'Invalid reverse_speed ({self.reverse_speed}): must be a finite number < 0.'
            )

        non_negative_params = {
            'turn_cooldown': self.turn_cooldown,
            'side_preference_margin': self.side_preference_margin,
        }
        for name, value in non_negative_params.items():
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(
                    f'Invalid {name} ({value}): must be a finite number >= 0.'
                )

        if self.max_turn_duration < self.minimum_turn_duration:
            raise ValueError(
                f'max_turn_duration ({self.max_turn_duration}) must be >= '
                f'minimum_turn_duration ({self.minimum_turn_duration}).'
            )

        if self.max_reverse_duration < self.minimum_reverse_duration:
            raise ValueError(
                f'max_reverse_duration ({self.max_reverse_duration}) must be >= '
                f'minimum_reverse_duration ({self.minimum_reverse_duration}).'
            )

        if self.turn_side_abort_distance > self.min_turn_side_clearance:
            raise ValueError(
                f'turn_side_abort_distance ({self.turn_side_abort_distance}) must be <= '
                f'min_turn_side_clearance ({self.min_turn_side_clearance}).'
            )

        if self.min_turn_body_clearance > self.min_turn_side_clearance:
            raise ValueError(
                f'min_turn_body_clearance ({self.min_turn_body_clearance}) must be <= '
                f'min_turn_side_clearance ({self.min_turn_side_clearance}).'
            )

    @staticmethod
    def _sanitize_sector(status, distance):
        if status not in VALID_STATUSES or status == STATUS_UNKNOWN:
            return STATUS_UNKNOWN, float('nan')

        if not math.isfinite(distance) or distance <= 0.0:
            return STATUS_UNKNOWN, float('nan')

        return status, float(distance)

    def obstacle_callback(self, msg):

        self.front_status, self.front_distance = self._sanitize_sector(
            msg.front, msg.front_distance
        )
        self.left_status, self.left_distance = self._sanitize_sector(
            msg.left, msg.left_distance
        )
        self.rear_status, self.rear_distance = self._sanitize_sector(
            msg.rear, msg.rear_distance
        )
        self.right_status, self.right_distance = self._sanitize_sector(
            msg.right, msg.right_distance
        )

        self.last_sensor_update = self.get_clock().now()

    def reset_turn_state(self):
        self.turn_direction = None
        self.turn_start_time = None

    def reset_reverse_state(self):
        self.reversing = False
        self.reverse_start_time = None

    @staticmethod
    def _is_clear(status, distance, min_distance=0.0):
        return (
            status == STATUS_CLEAR
            and math.isfinite(distance)
            and distance >= min_distance
        )

    def can_reverse(self):
        return self._is_clear(
            self.rear_status,
            self.rear_distance,
            self.rear_safety_distance
        )

    @staticmethod
    def _has_known_clearance(status, distance, min_distance):
        return (
            status != STATUS_UNKNOWN
            and math.isfinite(distance)
            and distance >= min_distance
        )

    def _has_body_swing_clearance(self, direction):
        # Verify rear and opposite side clear the robot's rear-corner swing (1.377 m).
        rear_safe = self._has_known_clearance(
            self.rear_status,
            self.rear_distance,
            self.min_turn_body_clearance
        )
        if not rear_safe:
            return False

        if direction == 'left':
            return self._has_known_clearance(
                self.right_status,
                self.right_distance,
                self.min_turn_body_clearance
            )
        if direction == 'right':
            return self._has_known_clearance(
                self.left_status,
                self.left_distance,
                self.min_turn_body_clearance
            )
        return False

    def _is_side_safe_for_active_turn(self, direction):
        if not self._has_body_swing_clearance(direction):
            return False

        if direction == 'left':
            return self._is_clear(
                self.left_status,
                self.left_distance,
                self.turn_side_abort_distance
            )
        if direction == 'right':
            return self._is_clear(
                self.right_status,
                self.right_distance,
                self.turn_side_abort_distance
            )
        return False

    def start_reverse(self, now):
        self.reset_turn_state()
        self.reversing = True
        self.reverse_start_time = now

    def choose_turn_direction(self):

        left_safe = (
            self._is_clear(
                self.left_status,
                self.left_distance,
                self.min_turn_side_clearance
            )
            and self._has_body_swing_clearance('left')
        )
        right_safe = (
            self._is_clear(
                self.right_status,
                self.right_distance,
                self.min_turn_side_clearance
            )
            and self._has_body_swing_clearance('right')
        )

        # When both sides are safely clear, prefer the side with more open space.
        if left_safe and right_safe:
            if (
                self.right_distance
                > self.left_distance + self.side_preference_margin
            ):
                return 'right'
            return 'left'

        if left_safe:
            return 'left'

        if right_safe:
            return 'right'

        return None

    def decide_action(self, now=None):

        # SAFETY CHECK 1: Wait until the first sensor message arrives.
        if self.last_sensor_update is None:
            return 'WAIT FOR SENSOR DATA'

        # SAFETY CHECK 2: Stop if sensor data becomes stale or clock resets.
        if now is None:
            now = self.get_clock().now()
        elapsed = (now - self.last_sensor_update).nanoseconds / 1e9

        if elapsed < 0.0 or elapsed > self.sensor_timeout:
            self.reset_turn_state()
            self.reset_reverse_state()
            self.turn_abort_time = None
            self.reverse_exhausted = False
            if elapsed < 0.0:
                # Clock jumped backward (e.g. sim reset): require a fresh scan.
                self.last_sensor_update = None
            return 'SENSOR TIMEOUT - STOP'

        # STATE 1: Continue an active reverse-escape maneuver.
        if self.reversing:

            # Immediately stop reversing if anything behind gets too close or unknown.
            if not self.can_reverse():
                self.reset_reverse_state()
                self.turn_abort_time = now
                return 'STOP'

            reverse_elapsed = (now - self.reverse_start_time).nanoseconds / 1e9

            left_open = self._is_clear(
                self.left_status,
                self.left_distance,
                self.reverse_exit_side_clearance
            )
            right_open = self._is_clear(
                self.right_status,
                self.right_distance,
                self.reverse_exit_side_clearance
            )

            # Exit reverse once backed out enough and a side has room to turn.
            if reverse_elapsed >= self.minimum_reverse_duration and (
                left_open or right_open
            ):
                self.reset_reverse_state()
                self.reverse_exhausted = False
                direction = self.choose_turn_direction()
                if direction == 'left':
                    self.turn_direction = 'left'
                    self.turn_start_time = now
                    return 'TURN LEFT'
                if direction == 'right':
                    self.turn_direction = 'right'
                    self.turn_start_time = now
                    return 'TURN RIGHT'
                return 'STOP'

            # Safety cap so the robot does not reverse indefinitely.
            if reverse_elapsed >= self.max_reverse_duration:
                self.reset_reverse_state()
                self.reverse_exhausted = True
                self.turn_abort_time = now
                return 'STOP'

            return 'REVERSE'

        # STATE 2: Continue an active turn.
        if self.turn_direction is not None:

            # Continuously monitor the selected turning side for safety.
            if not self._is_side_safe_for_active_turn(self.turn_direction):
                self.reset_turn_state()
                self.turn_abort_time = now
                return 'STOP'

            turn_elapsed = (now - self.turn_start_time).nanoseconds / 1e9

            # End the turn only after the minimum duration and enough front clearance.
            if (
                turn_elapsed >= self.minimum_turn_duration
                and self._is_clear(
                    self.front_status,
                    self.front_distance,
                    self.front_clearance_distance
                )
            ):
                self.reset_turn_state()
                self.reverse_exhausted = False
                return 'MOVE FORWARD'

            # If turning too long in a tight space, back out if rear is safe.
            if turn_elapsed >= self.max_turn_duration:
                self.reset_turn_state()
                if self.can_reverse() and not self.reverse_exhausted:
                    self.start_reverse(now)
                    return 'REVERSE'
                self.turn_abort_time = now
                return 'STOP'

            if self.turn_direction == 'left':
                return 'TURN LEFT'

            return 'TURN RIGHT'

        # STATE 3: No active turn or reverse.
        if self._is_clear(self.front_status, self.front_distance):
            self.turn_abort_time = None
            self.reverse_exhausted = False
            return 'MOVE FORWARD'

        # Pause briefly after an aborted maneuver to avoid rapid oscillation.
        if self.turn_abort_time is not None:
            cooldown_elapsed = (now - self.turn_abort_time).nanoseconds / 1e9
            if 0.0 <= cooldown_elapsed < self.turn_cooldown:
                return 'STOP'
            self.turn_abort_time = None

        direction = self.choose_turn_direction()

        if direction == 'left':
            self.turn_direction = 'left'
            self.turn_start_time = now
            self.reverse_exhausted = False
            return 'TURN LEFT'

        if direction == 'right':
            self.turn_direction = 'right'
            self.turn_start_time = now
            self.reverse_exhausted = False
            return 'TURN RIGHT'

        # Front, left, and right are all blocked: reverse out if rear is safe.
        if self.can_reverse() and not self.reverse_exhausted:
            self.start_reverse(now)
            return 'REVERSE'

        # Fail safe when all four directions are blocked, unknown, or reverse exhausted.
        return 'STOP'

    def build_velocity_command(self, decision, now=None):

        if now is None:
            now = self.get_clock().now()

        cmd = TwistStamped()
        cmd.header.stamp = now.to_msg()
        cmd.header.frame_id = 'base_link'

        if decision == 'MOVE FORWARD':
            cmd.twist.linear.x = self.linear_speed
            cmd.twist.angular.z = 0.0
        elif decision == 'REVERSE':
            cmd.twist.linear.x = self.reverse_speed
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

        return cmd

    def publish_velocity(self, decision):

        if not self.enable_movement or self.publisher is None:
            return

        cmd = self.build_velocity_command(decision)
        self.publisher.publish(cmd)

    def stop_robot(self):

        if not self.enable_movement or self.publisher is None:
            return False

        if not rclpy.ok():
            return False

        try:
            cmd = self.build_velocity_command('STOP')
            self.publisher.publish(cmd)
            self.get_logger().info('Published zero-velocity stop command.')
            return True
        except Exception as exc:
            self.get_logger().warn(
                f'Failed to publish zero-velocity stop command: {exc}'
            )
            return False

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

    # Disable rclpy's default SIGINT shutdown so we can publish a final
    # zero-velocity stop command cleanly before shutting down the context.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)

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

