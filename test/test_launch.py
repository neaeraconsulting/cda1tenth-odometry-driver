"""The launch files must hand every node usable parameters."""

import pathlib

import pytest
import yaml
from conftest import ROOT, load_launch_file
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters

CONFIG = yaml.safe_load((ROOT / "config" / "car_params.yaml").read_text())


def launched_parameters(launch_file, **arguments):
    """Return the parameters each node would start with, keyed by executable."""
    context = LaunchContext()
    context.launch_configurations.update(arguments)
    nodes = {}
    for entity in load_launch_file(launch_file).generate_launch_description().entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.visit(context)
        elif isinstance(entity, Node):
            merged = {}
            for source in evaluate_parameters(context, entity._Node__parameters):
                if isinstance(source, pathlib.Path):
                    source = yaml.safe_load(source.read_text())["car_odometry_node"]
                    source = source["ros__parameters"]
                merged.update(source)
            nodes[entity._Node__node_executable] = merged
    return nodes


@pytest.mark.parametrize("launch_file", ["car_odometry.launch.py", "car_system.launch.py"])
def test_car_params_file_is_used(launch_file):
    parameters = launched_parameters(launch_file)["odometry_node.py"]
    for name, value in CONFIG["car_odometry_node"]["ros__parameters"].items():
        assert name in parameters, f"{name} from car_params.yaml is ignored"
        assert parameters[name] == value


@pytest.mark.parametrize("launch_file", ["car_odometry.launch.py", "car_system.launch.py"])
def test_launch_arguments_override_the_file(launch_file):
    parameters = launched_parameters(launch_file, wheel_radius="0.04", encoder_offset="201.5")
    assert parameters["odometry_node.py"]["wheel_radius"] == 0.04
    assert parameters["odometry_node.py"]["encoder_offset"] == 201.5


@pytest.mark.parametrize(
    "launch_file, argument, executable",
    [
        ("car_odometry.launch.py", "publish_rate", "odometry_node.py"),
        ("car_system.launch.py", "publish_rate", "odometry_node.py"),
        ("car_system.launch.py", "cmd_vel_filter_rate", "cmd_vel_filter.py"),
        ("cmd_vel_filter.launch.py", "publish_rate", "cmd_vel_filter.py"),
    ],
)
def test_whole_number_rates_are_accepted(launch_file, argument, executable):
    value = launched_parameters(launch_file, **{argument: "50"})[executable]["publish_rate"]
    assert isinstance(value, float), "rclpy rejects integers for a floating point parameter"


@pytest.mark.parametrize(
    "launch_file, argument",
    [("cmd_vel_filter.launch.py", "command_timeout"), ("car_system.launch.py", "command_timeout")],
)
def test_command_timeout_can_be_set(launch_file, argument):
    parameters = launched_parameters(launch_file, **{argument: "1"})
    assert parameters["cmd_vel_filter.py"]["command_timeout"] == 1.0
