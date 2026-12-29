import importlib.util
import math
import time
from pathlib import Path

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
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
        executor.spin_once(timeout_sec=0.05)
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

        scan_pub = harness.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        harness.create_subscription(ObstacleStatus, '/obstacle_status', received_status.append, 10)
        harness.create_subscription(TwistStamped, '/diff_drive_base_controller/cmd_vel', received_cmd.append, 10)

        executor.add_node(detector)
        executor.add_node(decision)
        executor.add_node(harness)

        # 1. Open space -> CLEAR -> MOVE FORWARD (+0.75 m/s)
        open_scan = make_scan([8.0] * 360)
        assert spin_until(
            executor,
            lambda: (
                scan_pub.publish(open_scan) is None
                and len(received_cmd) > 0
                and math.isclose(received_cmd[-1].twist.linear.x, 0.75)
            ),
            timeout_sec=3.0
        )
        assert received_status[-1].front == 'CLEAR'

        # 2. Front + Left blocked, Right clear -> TURN RIGHT (-1.05 rad/s)
        ranges_turn_right = [8.0] * 360
        ranges_turn_right[180] = 2.0  # front
        ranges_turn_right[270] = 1.4  # left
        turn_scan = make_scan(ranges_turn_right)
        assert spin_until(
            executor,
            lambda: (
                scan_pub.publish(turn_scan) is None
                and len(received_cmd) > 0
                and math.isclose(received_cmd[-1].twist.angular.z, -1.05)
            ),
            timeout_sec=3.0
        )
        assert received_status[-1].front == 'OBSTACLE'
        assert received_status[-1].left == 'OBSTACLE'
        assert received_status[-1].right == 'CLEAR'

        # 3. Shutdown zero-velocity stop command
        received_cmd.clear()
        assert decision.stop_robot() is True
        assert spin_until(
            executor,
            lambda: (
                len(received_cmd) > 0
                and math.isclose(received_cmd[-1].twist.linear.x, 0.0)
                and math.isclose(received_cmd[-1].twist.angular.z, 0.0)
            ),
            timeout_sec=2.0
        )
    finally:
        executor.shutdown()
        for n in (harness, decision, detector):
            if n is not None:
                n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
