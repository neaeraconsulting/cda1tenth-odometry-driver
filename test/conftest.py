import importlib.util
import pathlib
import sys

import pytest
import rclpy
from rclpy.time import Time

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))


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


def load_launch_file(name):
    spec = importlib.util.spec_from_file_location("launch_file", ROOT / "launch" / name)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module
