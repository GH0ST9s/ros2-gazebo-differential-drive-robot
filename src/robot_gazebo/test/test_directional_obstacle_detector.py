import importlib.util
import math
from pathlib import Path

import pytest
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import LaserScan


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


@pytest.fixture(scope='module', autouse=True)
def rclpy_context():
    rclpy.init()
    yield
    if rclpy.ok():
        rclpy.shutdown()


def make_scan(ranges, angle_min=-math.pi, angle_increment=None,
              range_min=0.12, range_max=8.0):
    msg = LaserScan()
    msg.angle_min = float(angle_min)
    if angle_increment is None:
        angle_increment = (2.0 * math.pi / len(ranges)) if ranges else 0.0
    msg.angle_increment = float(angle_increment)
    msg.range_min = float(range_min)
    msg.range_max = float(range_max)
    msg.ranges = [float(r) for r in ranges]
    return msg


def test_open_space_inf_maps_to_clear():
    node = detector_mod.DirectionalObstacleDetector()
    try:
        scan = make_scan([float('inf')] * 360)
        status = node.classify_scan(scan)

        assert status.front == detector_mod.STATUS_CLEAR
        assert status.left == detector_mod.STATUS_CLEAR
        assert status.rear == detector_mod.STATUS_CLEAR
        assert status.right == detector_mod.STATUS_CLEAR
        # With lidar_offset_x = -0.15 m, range_max=8.0 m maps to 7.85 m directly ahead.
        assert math.isclose(status.front_distance, 7.85, rel_tol=1e-4)
        assert status.left_distance > 7.8
        assert status.right_distance > 7.8
        assert status.rear_distance > 8.0
    finally:
        node.destroy_node()


def test_lidar_to_base_link_offset_transform():
    node = detector_mod.DirectionalObstacleDetector()
    try:
        ranges = [8.0] * 360
        ranges[180] = 3.0   # 0 deg in lidar_link -> x_base = 3.0 - 0.15 = 2.85 m (CLEAR > 2.75 m)
        ranges[270] = 2.0   # +90 deg in lidar_link -> hypot(-0.15, 2.0) = 2.0056 m (CLEAR > 1.85 m)
        ranges[90] = 1.8    # -90 deg in lidar_link -> hypot(-0.15, -1.8) = 1.8062 m (OBSTACLE <= 1.85 m)
        ranges[0] = 1.65    # -180 deg in lidar_link -> x_base = -1.65 - 0.15 = -1.80 m (OBSTACLE <= 1.85 m)

        status = node.classify_scan(make_scan(ranges))

        assert status.front == detector_mod.STATUS_CLEAR
        assert math.isclose(status.front_distance, 2.85, rel_tol=1e-4)
        assert status.left == detector_mod.STATUS_CLEAR
        assert math.isclose(status.left_distance, math.hypot(-0.15, 2.0), rel_tol=1e-4)
        assert status.right == detector_mod.STATUS_OBSTACLE
        assert math.isclose(status.right_distance, math.hypot(-0.15, -1.8), rel_tol=1e-4)
        assert status.rear == detector_mod.STATUS_OBSTACLE
        assert math.isclose(status.rear_distance, 1.80, rel_tol=1e-4)
    finally:
        node.destroy_node()


def test_directional_sector_classification():
    node = detector_mod.DirectionalObstacleDetector()
    try:
        # 360 samples from -180 deg to +179 deg in 1-degree steps
        ranges = [8.0] * 360
        ranges[180] = 2.65  # 0 deg -> 2.50 m in base_link (<= 2.75 m -> OBSTACLE)
        ranges[270] = 1.5   # +90 deg -> ~1.51 m in base_link (<= 1.85 m -> OBSTACLE)
        ranges[90] = 2.2    # -90 deg -> ~2.21 m in base_link (> 1.85 m -> CLEAR)
        ranges[0] = 1.55    # -180 deg -> 1.70 m in base_link (<= 1.85 m -> OBSTACLE)

        status = node.classify_scan(make_scan(ranges))

        assert status.front == detector_mod.STATUS_OBSTACLE
        assert math.isclose(status.front_distance, 2.50, rel_tol=1e-4)
        assert status.left == detector_mod.STATUS_OBSTACLE
        assert math.isclose(status.left_distance, math.hypot(-0.15, 1.5), rel_tol=1e-4)
        assert status.right == detector_mod.STATUS_CLEAR
        assert math.isclose(status.right_distance, math.hypot(-0.15, -2.2), rel_tol=1e-4)
        assert status.rear == detector_mod.STATUS_OBSTACLE
        assert math.isclose(status.rear_distance, 1.70, rel_tol=1e-4)
    finally:
        node.destroy_node()


def test_invalid_and_out_of_range_readings_become_unknown():
    node = detector_mod.DirectionalObstacleDetector()
    try:
        # All beams in front (-30..+30 deg -> indices 150..210) are invalid/out-of-range
        ranges = [8.0] * 360
        for idx in range(150, 211):
            if idx % 3 == 0:
                ranges[idx] = float('nan')
            elif idx % 3 == 1:
                ranges[idx] = -float('inf')
            else:
                ranges[idx] = 0.05  # below range_min=0.12

        status = node.classify_scan(make_scan(ranges))

        assert status.front == detector_mod.STATUS_UNKNOWN
        assert math.isnan(status.front_distance)
        assert status.left == detector_mod.STATUS_CLEAR
        assert status.right == detector_mod.STATUS_CLEAR
        assert status.rear == detector_mod.STATUS_CLEAR
    finally:
        node.destroy_node()


def test_empty_scan_returns_all_unknown():
    node = detector_mod.DirectionalObstacleDetector()
    try:
        status = node.classify_scan(make_scan([]))

        assert status.front == detector_mod.STATUS_UNKNOWN
        assert status.left == detector_mod.STATUS_UNKNOWN
        assert status.rear == detector_mod.STATUS_UNKNOWN
        assert status.right == detector_mod.STATUS_UNKNOWN
        assert math.isnan(status.front_distance)
    finally:
        node.destroy_node()


@pytest.mark.parametrize(
    'param_name, bad_value',
    [
        ('front_threshold', 0.0),
        ('front_threshold', -1.5),
        ('side_threshold', 0.0),
        ('side_threshold', -0.5),
        ('front_angle_deg', 0.0),
        ('front_angle_deg', 135.0),
        ('front_angle_deg', 180.0),
        ('lidar_offset_x', float('nan')),
        ('lidar_offset_y', float('inf')),
    ]
)
def test_invalid_detector_parameters_rejected(param_name, bad_value):
    with pytest.raises(ValueError):
        node = detector_mod.DirectionalObstacleDetector(
            parameter_overrides=[Parameter(param_name, value=bad_value)]
        )
        node.destroy_node()
