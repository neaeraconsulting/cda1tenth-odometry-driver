import importlib.util
import math
import pathlib
import sys

import pytest
import rclpy
from rclpy.parameter import Parameter
from rclpy.time import Time

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

SPEED = 0.3
SPEED_RPM = SPEED / (2 * math.pi * 0.0325) * 60


class FakeClock:
    """Stands in for a ROS clock so tests control the time."""

    def __init__(self):
        self.seconds = 1000.0

    def now(self):
        return Time(nanoseconds=round(self.seconds * 1e9))

    def advance(self, seconds):
        self.seconds += seconds


class Recorder:
    """Stands in for a publisher and keeps everything published."""

    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


@pytest.fixture
def ros():
    """Start ROS with optional node parameters, and shut it down afterwards."""
    started = []

    def start(**parameters):
        args = ["--ros-args"]
        for name, value in parameters.items():
            args += ["-p", f"{name}:={value}"]
        rclpy.init(args=args)
        started.append(True)

    yield start
    if started:
        rclpy.shutdown()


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
    from car_state_msg.msg import CarState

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


def set_parameters(node, **parameters):
    return node.set_parameters_atomically(
        [Parameter(name, value=value) for name, value in parameters.items()]
    )


def load_launch_file(name):
    spec = importlib.util.spec_from_file_location("launch_file", ROOT / "launch" / name)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module
