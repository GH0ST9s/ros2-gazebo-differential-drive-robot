import importlib.util
import math
from pathlib import Path

import pytest
import rclpy
from rclpy.parameter import Parameter
from rclpy.time import Time
from robot_interfaces.msg import ObstacleStatus


SCRIPTS_DIR = Path(__file__).resolve().parent.parent / 'scripts'


def load_module(name, filename):
    spec = importlib.util.spec_from_file_location(name, SCRIPTS_DIR / filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


decision_mod = load_module(
    'obstacle_avoidance_decision',
    'obstacle_avoidance_decision.py'
)

CLEAR = decision_mod.STATUS_CLEAR
OBSTACLE = decision_mod.STATUS_OBSTACLE
UNKNOWN = decision_mod.STATUS_UNKNOWN


@pytest.fixture(scope='module', autouse=True)
def rclpy_context():
    rclpy.init()
    yield
    if rclpy.ok():
        rclpy.shutdown()


def make_time(seconds):
    sec = int(seconds)
    nanosec = int(round((seconds - sec) * 1e9))
    return Time(seconds=sec, nanoseconds=nanosec)


def set_status(node, now_sec,
               front=(CLEAR, 8.0),
               left=(CLEAR, 8.0),
               right=(CLEAR, 8.0),
               rear=(CLEAR, 8.0)):
    msg = ObstacleStatus()
    msg.front, msg.front_distance = front[0], float(front[1])
    msg.left, msg.left_distance = left[0], float(left[1])
    msg.right, msg.right_distance = right[0], float(right[1])
    msg.rear, msg.rear_distance = rear[0], float(rear[1])
    node.obstacle_callback(msg)
    node.last_sensor_update = make_time(now_sec)


def create_decision_node(overrides=None):
    return decision_mod.ObstacleAvoidanceDecision(
        parameter_overrides=overrides or []
    )


def test_movement_disabled_by_default():
    node = decision_mod.ObstacleAvoidanceDecision()
    try:
        assert node.enable_movement is False
        assert node.publisher is None
        assert node.decide_action(make_time(1.0)) == 'WAIT FOR SENSOR DATA'
    finally:
        node.destroy_node()


# Scenario 1: Front clear -> move forward
def test_front_clear_moves_forward():
    node = create_decision_node()
    try:
        set_status(node, 10.0, front=(CLEAR, 5.0))
        decision = node.decide_action(make_time(10.1))
        assert decision == 'MOVE FORWARD'
        cmd = node.build_velocity_command(decision, make_time(10.1))
        assert math.isclose(cmd.twist.linear.x, 0.75)
        assert math.isclose(cmd.twist.angular.z, 0.0)
    finally:
        node.destroy_node()


# Scenario 2: Front blocked, left clear, right blocked (but >= 1.60 m tail swing) -> turn left
def test_front_blocked_left_clear_turns_left():
    node = create_decision_node()
    try:
        set_status(
            node, 10.0,
            front=(OBSTACLE, 2.5),
            left=(CLEAR, 4.0),
            right=(OBSTACLE, 1.70),
            rear=(CLEAR, 8.0),
        )
        assert node.decide_action(make_time(10.1)) == 'TURN LEFT'
    finally:
        node.destroy_node()


# Scenario 3: Front blocked, right clear, left blocked (but >= 1.60 m tail swing) -> turn right
def test_front_blocked_right_clear_turns_right():
    node = create_decision_node()
    try:
        set_status(
            node, 10.0,
            front=(OBSTACLE, 2.5),
            left=(OBSTACLE, 1.70),
            right=(CLEAR, 4.0),
            rear=(CLEAR, 8.0),
        )
        assert node.decide_action(make_time(10.1)) == 'TURN RIGHT'
    finally:
        node.destroy_node()


# Scenario 4: Front blocked, both sides clear -> select safer (wider) side
def test_front_blocked_both_sides_clear_prefers_wider_side():
    node = create_decision_node()
    try:
        set_status(
            node, 10.0,
            front=(OBSTACLE, 2.5),
            left=(CLEAR, 2.5),
            right=(CLEAR, 6.0),
            rear=(CLEAR, 8.0),
        )
        assert node.decide_action(make_time(10.1)) == 'TURN RIGHT'
    finally:
        node.destroy_node()

    node2 = create_decision_node()
    try:
        set_status(
            node2, 10.0,
            front=(OBSTACLE, 2.5),
            left=(CLEAR, 6.0),
            right=(CLEAR, 2.5),
            rear=(CLEAR, 8.0),
        )
        assert node2.decide_action(make_time(10.1)) == 'TURN LEFT'
    finally:
        node2.destroy_node()


# Scenario 5: Complete dead-end recovery (front+sides blocked, rear safe -> reverse -> turn -> forward)
def test_dead_end_recovery_sequence():
    node = create_decision_node()
    try:
        # 1-4: Boxed in with safe rear -> REVERSE
        set_status(
            node, 10.0,
            front=(OBSTACLE, 2.5),
            left=(OBSTACLE, 1.4),
            right=(OBSTACLE, 1.4),
            rear=(CLEAR, 8.0),
        )
        assert node.decide_action(make_time(10.1)) == 'REVERSE'

        # Still reversing before minimum_reverse_duration even if front barely clears
        set_status(
            node, 10.8,
            front=(CLEAR, 3.0),
            left=(OBSTACLE, 1.4),
            right=(OBSTACLE, 1.4),
            rear=(CLEAR, 7.5),
        )
        assert node.decide_action(make_time(10.9)) == 'REVERSE'

        # 5-7: After minimum_reverse_duration (1.5 s) and right side clears >= 2.0 m
        #      with left >= min_turn_body_clearance (1.60 m) -> TURN RIGHT
        set_status(
            node, 11.7,
            front=(OBSTACLE, 2.6),
            left=(OBSTACLE, 1.70),
            right=(CLEAR, 3.5),
            rear=(CLEAR, 6.5),
        )
        assert node.decide_action(make_time(11.8)) == 'TURN RIGHT'

        # 8: After minimum_turn_duration (0.5 s) and front clears >= 3.05 m -> MOVE FORWARD
        set_status(
            node, 12.5,
            front=(CLEAR, 3.5),
            left=(CLEAR, 2.5),
            right=(CLEAR, 4.0),
            rear=(CLEAR, 6.0),
        )
        assert node.decide_action(make_time(12.6)) == 'MOVE FORWARD'
    finally:
        node.destroy_node()


# Scenario 6: Rear becomes unsafe during reverse -> immediate STOP
def test_rear_unsafe_during_reverse_stops():
    node = create_decision_node()
    try:
        set_status(
            node, 10.0,
            front=(OBSTACLE, 2.5),
            left=(OBSTACLE, 1.4),
            right=(OBSTACLE, 1.4),
            rear=(CLEAR, 5.0),
        )
        assert node.decide_action(make_time(10.1)) == 'REVERSE'

        # Rear obstacle appears below rear_safety_distance (1.9 m)
        set_status(
            node, 10.4,
            front=(OBSTACLE, 2.6),
            left=(OBSTACLE, 1.4),
            right=(OBSTACLE, 1.4),
            rear=(OBSTACLE, 1.5),
        )
        assert node.decide_action(make_time(10.5)) == 'STOP'
        assert node.reversing is False
    finally:
        node.destroy_node()


# Scenario 7: Selected turning side becomes blocked -> abort, cooldown, then re-evaluate
def test_active_turn_side_blocked_aborts_and_reevaluates():
    node = create_decision_node()
    try:
        # Start turning left
        set_status(
            node, 10.0,
            front=(OBSTACLE, 2.5),
            left=(CLEAR, 4.0),
            right=(CLEAR, 3.0),
            rear=(CLEAR, 8.0),
        )
        assert node.decide_action(make_time(10.1)) == 'TURN LEFT'

        # Left side suddenly becomes blocked (1.70 m < 1.85 m side_threshold, >= 1.60 m tail swing) -> abort to STOP
        set_status(
            node, 10.3,
            front=(OBSTACLE, 2.5),
            left=(OBSTACLE, 1.70),
            right=(CLEAR, 3.0),
            rear=(CLEAR, 8.0),
        )
        assert node.decide_action(make_time(10.4)) == 'STOP'
        assert node.turn_direction is None

        # Within turn_cooldown (0.5 s) -> still STOP (anti-oscillation)
        set_status(
            node, 10.6,
            front=(OBSTACLE, 2.5),
            left=(OBSTACLE, 1.70),
            right=(CLEAR, 3.0),
            rear=(CLEAR, 8.0),
        )
        assert node.decide_action(make_time(10.7)) == 'STOP'

        # After cooldown expires (>= 0.5 s since 10.4) -> re-evaluate and turn right
        set_status(
            node, 11.0,
            front=(OBSTACLE, 2.5),
            left=(OBSTACLE, 1.70),
            right=(CLEAR, 3.0),
            rear=(CLEAR, 8.0),
        )
        assert node.decide_action(make_time(11.1)) == 'TURN RIGHT'
    finally:
        node.destroy_node()


# Tail-swing safety: opposite side or rear < min_turn_body_clearance (1.60 m) prevents/aborts turn
def test_tail_swing_clearance_blocks_and_aborts_unsafe_turn():
    # Case A: Front blocked, Left wide open, Right too close (1.40 m < 1.60 m), Rear safe -> REVERSE instead of spinning
    node = create_decision_node()
    try:
        set_status(
            node, 10.0,
            front=(OBSTACLE, 2.4),
            left=(CLEAR, 5.0),
            right=(OBSTACLE, 1.40),
            rear=(CLEAR, 6.0),
        )
        assert node.decide_action(make_time(10.1)) == 'REVERSE'
    finally:
        node.destroy_node()

    # Case B: Front blocked, Left wide open, Rear too close (1.40 m < 1.60 m) -> STOP (cannot safely turn or reverse)
    node2 = create_decision_node()
    try:
        set_status(
            node2, 10.0,
            front=(OBSTACLE, 2.4),
            left=(CLEAR, 5.0),
            right=(CLEAR, 5.0),
            rear=(OBSTACLE, 1.40),
        )
        assert node2.decide_action(make_time(10.1)) == 'STOP'
    finally:
        node2.destroy_node()

    # Case C: Active left turn aborts immediately if rear drops below min_turn_body_clearance (1.60 m)
    node3 = create_decision_node()
    try:
        set_status(
            node3, 10.0,
            front=(OBSTACLE, 2.4),
            left=(CLEAR, 4.0),
            right=(CLEAR, 3.0),
            rear=(CLEAR, 4.0),
        )
        assert node3.decide_action(make_time(10.1)) == 'TURN LEFT'

        set_status(
            node3, 10.3,
            front=(OBSTACLE, 2.4),
            left=(CLEAR, 4.0),
            right=(CLEAR, 3.0),
            rear=(OBSTACLE, 1.40),
        )
        assert node3.decide_action(make_time(10.4)) == 'STOP'
        assert node3.turn_direction is None
    finally:
        node3.destroy_node()


# Scenario 8: Sensor timeout (including during reverse & clock reset) -> STOP and wait for fresh data
def test_sensor_timeout_and_clock_reset_recovery():
    node = create_decision_node()
    try:
        # Enter reverse
        set_status(
            node, 10.0,
            front=(OBSTACLE, 2.5),
            left=(OBSTACLE, 1.4),
            right=(OBSTACLE, 1.4),
            rear=(CLEAR, 6.0),
        )
        assert node.decide_action(make_time(10.1)) == 'REVERSE'

        # Stale data (> 0.5 s) -> SENSOR TIMEOUT - STOP and reset reverse
        assert node.decide_action(make_time(10.7)) == 'SENSOR TIMEOUT - STOP'
        assert node.reversing is False

        # Backward clock jump (sim reset) -> STOP and require fresh scan
        set_status(node, 20.0, front=(CLEAR, 8.0))
        assert node.decide_action(make_time(20.1)) == 'MOVE FORWARD'
        assert node.decide_action(make_time(2.0)) == 'SENSOR TIMEOUT - STOP'
        assert node.last_sensor_update is None
        assert node.decide_action(make_time(2.2)) == 'WAIT FOR SENSOR DATA'

        # Fresh post-reset scan resumes safely
        set_status(node, 2.3, front=(CLEAR, 8.0))
        assert node.decide_action(make_time(2.4)) == 'MOVE FORWARD'
    finally:
        node.destroy_node()


# Scenario 9: Unknown or malformed sensor status -> never assumed CLEAR
def test_unknown_and_malformed_status_treated_as_unsafe():
    node = create_decision_node()
    try:
        # All UNKNOWN -> STOP (never forward, turn, or reverse)
        set_status(
            node, 10.0,
            front=(UNKNOWN, float('nan')),
            left=(UNKNOWN, float('nan')),
            right=(UNKNOWN, float('nan')),
            rear=(UNKNOWN, float('nan')),
        )
        assert node.decide_action(make_time(10.1)) == 'STOP'

        # Malformed message claiming CLEAR with NaN distance -> sanitized to UNKNOWN -> STOP
        set_status(
            node, 10.2,
            front=(CLEAR, float('nan')),
            left=('GARBAGE_STATUS', 5.0),
            right=(CLEAR, -2.0),
            rear=(CLEAR, float('inf')),
        )
        assert node.front_status == UNKNOWN
        assert node.left_status == UNKNOWN
        assert node.right_status == UNKNOWN
        assert node.rear_status == UNKNOWN
        assert node.decide_action(make_time(10.3)) == 'STOP'

        # Front blocked, side CLEAR but below min_turn_side_clearance (2.0 m) -> does not turn there
        set_status(
            node, 10.4,
            front=(OBSTACLE, 2.5),
            left=(CLEAR, 1.9),
            right=(OBSTACLE, 1.4),
            rear=(OBSTACLE, 1.4),
        )
        assert node.decide_action(make_time(10.5)) == 'STOP'
    finally:
        node.destroy_node()


# Scenario 10: Maximum turn duration reached -> reverse if rear safe, else STOP
def test_max_turn_duration_recovery_and_stop():
    node = create_decision_node()
    try:
        set_status(
            node, 10.0,
            front=(OBSTACLE, 2.5),
            left=(CLEAR, 3.0),
            right=(OBSTACLE, 1.70),
            rear=(CLEAR, 6.0),
        )
        assert node.decide_action(make_time(10.1)) == 'TURN LEFT'

        # Keep refreshing status until max_turn_duration (6.0 s) expires -> REVERSE
        set_status(
            node, 16.2,
            front=(OBSTACLE, 2.5),
            left=(CLEAR, 3.0),
            right=(OBSTACLE, 1.70),
            rear=(CLEAR, 6.0),
        )
        assert node.decide_action(make_time(16.3)) == 'REVERSE'
    finally:
        node.destroy_node()

    # If rear has body-swing clearance (1.70 m >= 1.60 m) but is unsafe to reverse (< 2.05 m) -> STOP
    node2 = create_decision_node()
    try:
        set_status(
            node2, 10.0,
            front=(OBSTACLE, 2.5),
            left=(CLEAR, 3.0),
            right=(OBSTACLE, 1.70),
            rear=(OBSTACLE, 1.70),
        )
        assert node2.decide_action(make_time(10.1)) == 'TURN LEFT'

        set_status(
            node2, 16.2,
            front=(OBSTACLE, 2.5),
            left=(CLEAR, 3.0),
            right=(OBSTACLE, 1.70),
            rear=(OBSTACLE, 1.70),
        )
        assert node2.decide_action(make_time(16.3)) == 'STOP'
    finally:
        node2.destroy_node()


# Scenario 11: Maximum reverse duration reached -> STOP without endless reverse loop
def test_max_reverse_duration_stops_safely():
    node = create_decision_node()
    try:
        set_status(
            node, 10.0,
            front=(OBSTACLE, 2.5),
            left=(OBSTACLE, 1.4),
            right=(OBSTACLE, 1.4),
            rear=(CLEAR, 8.0),
        )
        assert node.decide_action(make_time(10.1)) == 'REVERSE'

        # Reach max_reverse_duration (5.0 s) with both sides still blocked -> STOP
        set_status(
            node, 15.2,
            front=(OBSTACLE, 2.5),
            left=(OBSTACLE, 1.4),
            right=(OBSTACLE, 1.4),
            rear=(CLEAR, 8.0),
        )
        assert node.decide_action(make_time(15.3)) == 'STOP'
        assert node.reverse_exhausted is True

        # Even after turn_cooldown expires, stays STOP (no endless reverse loop)
        set_status(
            node, 16.0,
            front=(OBSTACLE, 2.5),
            left=(OBSTACLE, 1.4),
            right=(OBSTACLE, 1.4),
            rear=(CLEAR, 8.0),
        )
        assert node.decide_action(make_time(16.1)) == 'STOP'

        # Once a side clears >= 2.0 m (and opposite side clears >= 1.60 m), resumes escaping via turn
        set_status(
            node, 16.2,
            front=(OBSTACLE, 2.5),
            left=(CLEAR, 3.0),
            right=(OBSTACLE, 1.70),
            rear=(CLEAR, 8.0),
        )
        assert node.decide_action(make_time(16.3)) == 'TURN LEFT'
    finally:
        node.destroy_node()


# Scenario 12: Shutdown publishes zero-velocity TwistStamped command
def test_shutdown_publishes_zero_velocity():
    node = create_decision_node([Parameter('enable_movement', value=True)])
    published = []

    class FakePublisher:
        def publish(self, msg):
            published.append(msg)

    try:
        node.publisher = FakePublisher()
        assert node.stop_robot() is True
        assert len(published) == 1
        assert published[0].header.frame_id == 'base_link'
        assert published[0].twist.linear.x == 0.0
        assert published[0].twist.angular.z == 0.0
    finally:
        node.destroy_node()


@pytest.mark.parametrize(
    'overrides',
    [
        [Parameter('linear_speed', value=0.0)],
        [Parameter('linear_speed', value=-0.5)],
        [Parameter('turn_speed', value=0.0)],
        [Parameter('reverse_speed', value=0.0)],
        [Parameter('reverse_speed', value=0.5)],
        [Parameter('sensor_timeout', value=0.0)],
        [Parameter('minimum_turn_duration', value=0.0)],
        [Parameter('minimum_turn_duration', value=7.0), Parameter('max_turn_duration', value=6.0)],
        [Parameter('minimum_reverse_duration', value=6.0), Parameter('max_reverse_duration', value=5.0)],
        [Parameter('turn_side_abort_distance', value=2.5), Parameter('min_turn_side_clearance', value=2.0)],
        [Parameter('min_turn_body_clearance', value=0.0)],
        [Parameter('min_turn_body_clearance', value=2.5), Parameter('min_turn_side_clearance', value=2.0)],
        [Parameter('turn_cooldown', value=-0.1)],
        [Parameter('side_preference_margin', value=-0.1)],
    ]
)
def test_invalid_decision_parameters_rejected(overrides):
    with pytest.raises(ValueError):
        node = create_decision_node(overrides)
        node.destroy_node()
