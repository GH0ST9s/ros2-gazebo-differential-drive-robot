import importlib.util
import math
import time
from pathlib import Path

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import LaserScan
from robot_interfaces.msg import ObstacleStatus


SCRIPTS_DIR = Path(__file__).resolve().parent.parent / 'scripts'


def load_module(name, filename):
    spec = importlib.util.spec_from_file_location(name, SCRIPTS_DIR / filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


detector_mod = load_module(
    'directional_obstacle_detector',
    'directional_obstacle_detector.py'
)
decision_mod = load_module(
    'obstacle_avoidance_decision',
    'obstacle_avoidance_decision.py'
)


def make_scan(ranges):
    msg = LaserScan()
    msg.angle_min = -math.pi
    msg.angle_increment = 2.0 * math.pi / len(ranges)
    msg.range_min = 0.12
    msg.range_max = 8.0
    msg.ranges = [float(r) for r in ranges]
    return msg


def spin_until(executor, predicate, timeout_sec=3.0):
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.02)
        if predicate():
            return True
    return False


def test_detector_to_decision_end_to_end():
    rclpy.init()
    detector = None
    decision = None
    harness = None
    executor = SingleThreadedExecutor()

    try:
        detector = detector_mod.DirectionalObstacleDetector()

        # Enable movement strictly inside this isolated test node (default stays False).
        decision = decision_mod.ObstacleAvoidanceDecision(
            parameter_overrides=[Parameter('enable_movement', value=True)]
        )
        harness = Node('integration_test_harness')

        received_status = []
        received_cmd = []

        scan_pub = harness.create_publisher(
            LaserScan, '/scan', qos_profile_sensor_data
        )
        harness.create_subscription(
            ObstacleStatus, '/obstacle_status', received_status.append, 10
        )
        harness.create_subscription(
            TwistStamped, '/diff_drive_base_controller/cmd_vel',
            received_cmd.append, 10
        )

        executor.add_node(detector)
        executor.add_node(decision)
        executor.add_node(harness)

        # Wait for DDS discovery before publishing any scan so single publishes are not dropped.
        assert spin_until(
            executor,
            lambda: (
                scan_pub.get_subscription_count() >= 1
                and detector.publisher.get_subscription_count() >= 2
                and decision.publisher.get_subscription_count() >= 1
            ),
            timeout_sec=3.0
        ), 'DDS endpoints failed to match before test start'

        def publish_once_and_verify(scan, expected_status, expected_linear_x, expected_angular_z):
            prev_update = decision.last_sensor_update
            received_status.clear()
            scan_pub.publish(scan)

            # 1. Wait for /obstacle_status produced by this exact scan.
            assert spin_until(
                executor,
                lambda: len(received_status) >= 1,
                timeout_sec=2.0
            ), 'Timed out waiting for /obstacle_status'

            status_msg = received_status[0]
            assert status_msg.front == expected_status['front']
            assert status_msg.left == expected_status['left']
            assert status_msg.right == expected_status['right']
            assert status_msg.rear == expected_status['rear']

            # 2. Wait until decision node processes this fresh /obstacle_status update.
            assert spin_until(
                executor,
                lambda: (
                    decision.last_sensor_update is not None
                    and decision.last_sensor_update != prev_update
                    and decision.front_status == expected_status['front']
                    and decision.left_status == expected_status['left']
                    and decision.right_status == expected_status['right']
                    and decision.rear_status == expected_status['rear']
                ),
                timeout_sec=2.0
            ), 'Decision node did not process updated /obstacle_status'

            update_time = decision.last_sensor_update
            received_cmd.clear()

            # 3. Wait for the first cmd_vel stamped AT OR AFTER update_time
            #    so no in-flight message from a prior tick can satisfy this check.
            fresh_cmds = []

            def got_fresh_cmd():
                for msg in received_cmd:
                    if Time.from_msg(msg.header.stamp) >= update_time:
                        fresh_cmds.append(msg)
                        return True
                return False

            assert spin_until(
                executor,
                got_fresh_cmd,
                timeout_sec=2.0
            ), 'Timed out waiting for fresh cmd_vel'

            cmd = fresh_cmds[0]
            assert cmd.header.frame_id == 'base_link'
            assert math.isclose(cmd.twist.linear.x, expected_linear_x, abs_tol=1e-6)
            assert math.isclose(cmd.twist.angular.z, expected_angular_z, abs_tol=1e-6)

        # Scenario 1: Open space -> CLEAR -> MOVE FORWARD (+0.75 m/s)
        publish_once_and_verify(
            make_scan([8.0] * 360),
            {'front': 'CLEAR', 'left': 'CLEAR', 'right': 'CLEAR', 'rear': 'CLEAR'},
            expected_linear_x=0.75,
            expected_angular_z=0.0,
        )

        # Scenario 2: Front + Left blocked (Left=1.70 m >= 1.60 m tail swing), Right clear -> TURN RIGHT (-1.05 rad/s)
        ranges_turn_right = [8.0] * 360
        ranges_turn_right[180] = 2.0  # front (1.85 m in base_link <= 2.75 m)
        ranges_turn_right[270] = 1.70  # left (~1.71 m in base_link <= 1.85 m, >= 1.60 m tail swing)
        publish_once_and_verify(
            make_scan(ranges_turn_right),
            {'front': 'OBSTACLE', 'left': 'OBSTACLE', 'right': 'CLEAR', 'rear': 'CLEAR'},
            expected_linear_x=0.0,
            expected_angular_z=-1.05,
        )

        # Scenario 3: Active turning side (Right) becomes blocked -> abort to STOP (0.0, 0.0)
        ranges_abort = [8.0] * 360
        ranges_abort[180] = 2.0   # front
        ranges_abort[270] = 1.70  # left
        ranges_abort[90] = 1.40   # right (blocks active right turn)
        publish_once_and_verify(
            make_scan(ranges_abort),
            {'front': 'OBSTACLE', 'left': 'OBSTACLE', 'right': 'OBSTACLE', 'rear': 'CLEAR'},
            expected_linear_x=0.0,
            expected_angular_z=0.0,
        )

        # Scenario 4: Shutdown zero-velocity stop command (timer cancelled so only stop_robot publishes)
        decision.timer.cancel()
        stop_time = decision.get_clock().now()
        received_cmd.clear()
        assert decision.stop_robot() is True
        stop_cmds = []

        def got_stop_cmd():
            for msg in received_cmd:
                if Time.from_msg(msg.header.stamp) >= stop_time:
                    stop_cmds.append(msg)
                    return True
            return False

        assert spin_until(
            executor,
            got_stop_cmd,
            timeout_sec=2.0
        ), 'Timed out waiting for shutdown stop command'

        stop_cmd = stop_cmds[0]
        assert stop_cmd.header.frame_id == 'base_link'
        assert math.isclose(stop_cmd.twist.linear.x, 0.0, abs_tol=1e-6)
        assert math.isclose(stop_cmd.twist.angular.z, 0.0, abs_tol=1e-6)
    finally:
        executor.shutdown()
        for n in (harness, decision, detector):
            if n is not None:
                n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
