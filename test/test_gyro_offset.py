"""The gyro reads a small rate even at rest. That must not turn the heading."""

import math
import random

import pytest
from conftest import SPEED_RPM, car_state, drive, set_parameters

# Typical LSM6DSO zero-rate level: 1 degree per second
OFFSET = math.radians(1.0)
NOISE = 0.001
# One encoder tick between two 20 ms firmware readings
ONE_TICK_RPM = 60 / 4096 / 0.02


def park(node, seconds, offset=OFFSET, rpm=0.0):
    """Leave the car still, with the noise and encoder flicker of a real one."""
    rng = random.Random(1)
    for step in range(round(seconds * 20)):
        node.clock.advance(0.05)
        flicker = rpm * (-1) ** step
        node.car_state_callback(car_state(flicker, offset + rng.gauss(0, NOISE)))


@pytest.mark.parametrize("offset", [OFFSET, -OFFSET, 3 * OFFSET])
def test_heading_holds_while_parked(make_node, offset):
    node = make_node()
    park(node, 60.0, offset)
    assert math.degrees(node.theta) == pytest.approx(0.0, abs=0.1)
    assert node.odom_publisher.messages[-1].twist.twist.angular.z == 0.0


def test_heading_holds_when_the_encoder_flickers(make_node):
    node = make_node()
    park(node, 60.0, rpm=ONE_TICK_RPM)
    assert math.degrees(node.theta) == pytest.approx(0.0, abs=0.1)


def test_straight_drive_stays_straight_after_parking(make_node):
    node = make_node()
    park(node, 2.0)
    drive(node, 60.0, gyro_z=OFFSET)
    assert math.degrees(node.theta) == pytest.approx(0.0, abs=3.0)


def test_turn_is_measured_without_the_offset(make_node):
    node = make_node()
    park(node, 2.0)
    drive(node, 4.0, gyro_z=0.5 + OFFSET)
    assert node.theta == pytest.approx(2.0, abs=0.04)


def test_offset_is_learned_again_at_each_stop(make_node):
    node = make_node()
    park(node, 2.0, OFFSET)
    drive(node, 1.0, gyro_z=OFFSET)
    park(node, 2.0, 2 * OFFSET)
    before = node.theta
    drive(node, 30.0, gyro_z=2 * OFFSET)
    assert math.degrees(node.theta - before) == pytest.approx(0.0, abs=2.0)


# Real rotation must still count


def test_gentle_turn_while_driving_is_not_taken_for_an_offset(make_node):
    node = make_node()
    drive(node, 10.0, gyro_z=0.03)
    assert node.theta == pytest.approx(0.3, abs=0.01)


def test_turning_the_parked_car_by_hand_is_measured(make_node):
    node = make_node()
    park(node, 2.0)
    start = node.theta
    drive(node, 2.0, rpm=0.0, gyro_z=0.5 + OFFSET)
    park(node, 2.0)
    assert node.theta - start == pytest.approx(1.0, abs=0.05)


def test_one_turning_wheel_is_not_parked(make_node):
    node = make_node()
    for _ in range(100):
        node.clock.advance(0.05)
        msg = car_state(SPEED_RPM, 0.03)
        msg.left_motor_rpm = -SPEED_RPM
        node.car_state_callback(msg)
    assert node.theta == pytest.approx(0.15, abs=0.01)


def test_correction_can_be_turned_off(make_node):
    node = make_node()
    park(node, 2.0)
    assert set_parameters(node, gyro_offset_limit=0.0).successful
    start = node.theta
    park(node, 10.0)
    assert math.degrees(node.theta - start) == pytest.approx(10.0, abs=0.5)


def test_negative_limit_is_rejected(make_node):
    assert not set_parameters(make_node(), gyro_offset_limit=-0.1).successful
