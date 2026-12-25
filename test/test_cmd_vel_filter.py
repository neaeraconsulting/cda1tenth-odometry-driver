"""The filter must keep the car driving only while something is commanding it."""

import math

import pytest
from conftest import FakeClock, Recorder
from geometry_msgs.msg import Twist
from rclpy.parameter import Parameter


@pytest.fixture
def make_filter(ros):
    nodes = []

    def make(**parameters):
        from cmd_vel_filter import CmdVelFilter

        ros(**parameters)
        node = CmdVelFilter()
        node.steady_clock = FakeClock()
        node.publisher = Recorder()
        nodes.append(node)
        return node

    yield make
    for node in nodes:
        node.destroy_node()


def command(linear_x=0.3, angular_z=0.5):
    msg = Twist()
    msg.linear.x = linear_x
    msg.angular.z = angular_z
    return msg


def output(node):
    node.publish_loop()
    msg = node.publisher.messages[-1]
    return msg.linear.x, msg.angular.z


def test_publishes_zero_before_the_first_command(make_filter):
    assert output(make_filter()) == (0.0, 0.0)


def test_repeats_the_latest_command(make_filter):
    node = make_filter()
    node.cmd_vel_callback(command())
    assert output(node) == (0.3, 0.5)
    node.steady_clock.advance(0.4)
    assert output(node) == (0.3, 0.5)


def test_stops_the_car_when_commands_stop_arriving(make_filter):
    node = make_filter()
    node.cmd_vel_callback(command())
    node.steady_clock.advance(0.6)
    assert output(node) == (0.0, 0.0)
    node.cmd_vel_callback(command())
    assert output(node) == (0.3, 0.5)


def test_command_timeout_can_be_changed(make_filter):
    node = make_filter(command_timeout=2.0)
    node.cmd_vel_callback(command())
    node.steady_clock.advance(1.9)
    assert output(node) == (0.3, 0.5)
    node.steady_clock.advance(0.2)
    assert output(node) == (0.0, 0.0)


@pytest.mark.parametrize("bad", [math.nan, math.inf])
def test_invalid_command_stops_the_car(make_filter, bad):
    node = make_filter()
    node.cmd_vel_callback(command())
    node.cmd_vel_callback(command(linear_x=bad))
    assert output(node) == (0.0, 0.0)


def test_publishes_at_20_hz_by_default(make_filter):
    assert make_filter().timer.timer_period_ns == 50_000_000


def test_uses_the_publish_rate_from_the_launch_file(make_filter):
    assert make_filter(publish_rate=40.0).timer.timer_period_ns == 25_000_000


def test_startup_only_settings_refuse_runtime_changes(make_filter):
    result = make_filter().set_parameters([Parameter("command_timeout", value=5.0)])
    assert not result[0].successful


@pytest.mark.parametrize("name", ["publish_rate", "command_timeout"])
def test_rejects_settings_that_cannot_work(ros, name):
    from cmd_vel_filter import CmdVelFilter

    ros(**{name: 0.0})
    with pytest.raises(ValueError, match=name):
        CmdVelFilter()
