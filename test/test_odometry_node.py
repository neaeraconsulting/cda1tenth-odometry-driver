"""Odometry must only report motion that was measured."""

import math

import pytest
from car_state_msg.msg import CarState
from conftest import FakeClock, Recorder
from rclpy.parameter import Parameter

SPEED = 0.3
SPEED_RPM = SPEED / (2 * math.pi * 0.0325) * 60


@pytest.fixture
def make_node(ros):
    nodes = []

    def make(**parameters):
        from odometry_node import CarOdometryNode

        ros(**parameters)
        node = CarOdometryNode()
        clock = FakeClock()
        node.get_clock = lambda: clock
        node.steady_clock = clock
        node.clock = clock
        node.last_time = clock.now()
        node.odom_publisher = Recorder()
        node.car_config_publisher = Recorder()
        nodes.append(node)
        return node

    yield make
    for node in nodes:
        node.destroy_node()


def car_state(rpm=SPEED_RPM, gyro_z=0.0):
    msg = CarState()
    msg.right_motor_rpm = rpm
    msg.left_motor_rpm = rpm
    msg.gyro_z = gyro_z
    return msg


def drive(node, seconds, **state):
    """Feed car states at 20 Hz while the 50 Hz timer runs, as on the car."""
    for step in range(round(seconds * 100)):
        node.clock.advance(0.01)
        if step % 5 == 0:
            node.car_state_callback(car_state(**state))
        if step % 2 == 0:
            node.publish_odometry()


def lose_car_state(node, seconds):
    for _ in range(round(seconds * 50)):
        node.clock.advance(0.02)
        node.publish_odometry()


def set_parameters(node, **parameters):
    return node.set_parameters_atomically(
        [Parameter(name, value=value) for name, value in parameters.items()]
    )


# Existing behaviour


def test_drives_straight(make_node):
    node = make_node()
    drive(node, 2.0)
    assert node.x == pytest.approx(0.6, abs=0.02)
    assert node.y == pytest.approx(0.0, abs=1e-6)
    assert node.odom_publisher.messages[-1].twist.twist.linear.x == pytest.approx(SPEED, abs=1e-3)


def test_heading_comes_from_the_gyro(make_node):
    node = make_node()
    drive(node, 1.0, gyro_z=0.5)
    assert node.theta == pytest.approx(0.5, abs=0.03)


def test_publishes_nothing_before_the_first_car_state(make_node):
    node = make_node()
    lose_car_state(node, 1.0)
    assert not node.odom_publisher.messages


def test_config_message_carries_the_parameters(make_node):
    node = make_node(encoder_offset=200.0, max_rpm=150.0)
    node.publish_car_config()
    msg = node.car_config_publisher.messages[-1]
    assert (msg.encoder_offset, msg.max_rpm, msg.wheel_radius) == (200.0, 150.0, 0.0325)


# Missing or bad data


def test_position_does_not_run_away_when_car_state_stops(make_node):
    node = make_node()
    drive(node, 1.0)
    start = node.x
    lose_car_state(node, 10.0)
    assert node.x - start < 0.2


def test_goes_quiet_when_car_state_stops(make_node):
    node = make_node()
    drive(node, 1.0)
    lose_car_state(node, 1.0)
    node.odom_publisher.messages.clear()
    lose_car_state(node, 1.0)
    assert not node.odom_publisher.messages


def test_outage_is_not_counted_as_travel(make_node):
    node = make_node()
    drive(node, 1.0)
    start = node.x
    node.clock.advance(0.9)
    drive(node, 0.1)
    assert node.x - start == pytest.approx(0.03, abs=0.02)


@pytest.mark.parametrize("bad", [math.nan, math.inf])
def test_invalid_car_state_does_not_corrupt_the_position(make_node, bad):
    node = make_node()
    drive(node, 1.0)
    node.clock.advance(0.05)
    node.car_state_callback(car_state(rpm=bad))
    assert math.isfinite(node.x)
    node.car_state_callback(car_state(gyro_z=math.nan))
    assert math.isfinite(node.theta)
    before = node.x
    drive(node, 1.0)
    assert node.x > before


# Parameters


def test_debug_log_frequency_zero_disables_logging(make_node):
    node = make_node(debug_log_frequency=0)
    drive(node, 0.5)
    assert node.odom_publisher.messages


@pytest.mark.parametrize(
    "name, value",
    [
        ("wheel_radius", 0.0),
        ("wheelbase", -0.1),
        ("track_width", -0.1),
        ("max_rpm", -300.0),
        ("max_steering_angle", -30.0),
        ("encoder_offset", 1000.0),
        ("wheel_radius", math.nan),
        ("max_rpm", math.inf),
        ("debug_log_frequency", -1),
    ],
)
def test_dangerous_values_are_rejected(make_node, name, value):
    node = make_node()
    before = getattr(node, name)
    result = set_parameters(node, **{name: value})
    assert not result.successful
    assert name in result.reason
    assert getattr(node, name) == before


def test_rejected_change_leaves_every_parameter_alone(make_node):
    node = make_node()
    assert not set_parameters(node, wheel_radius=0.05, publish_rate=0.0).successful
    assert node.wheel_radius == 0.0325


def test_bad_startup_value_is_reported_by_name(ros):
    from odometry_node import CarOdometryNode

    ros(publish_rate=0.0)
    with pytest.raises(ValueError, match="publish_rate"):
        CarOdometryNode()


def test_valid_change_is_applied(make_node):
    node = make_node()
    assert set_parameters(node, wheel_radius=0.05, publish_rate=10.0).successful
    assert node.wheel_radius == 0.05
    assert node.timer.timer_period_ns == 100_000_000


def test_built_in_ros_parameters_can_be_changed(make_node):
    assert set_parameters(make_node(), use_sim_time=True).successful


def test_covariance_comes_from_the_parameters(make_node):
    node = make_node(**{"position_covariance.yaw": 0.7, "velocity_covariance.vx": 0.02})
    assert node.odom_msg.pose.covariance[35] == 0.7
    assert node.odom_msg.twist.covariance[0] == 0.02
    assert node.odom_msg.pose.covariance[0] == 0.1
