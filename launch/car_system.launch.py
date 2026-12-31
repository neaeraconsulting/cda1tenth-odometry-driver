#!/usr/bin/env python3

from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# Defaults come from the config file, so per-car calibration only has to go there.
CONFIG_FILE = Path(__file__).resolve().parent.parent / "config" / "car_params.yaml"
CAR_PARAMS = yaml.safe_load(CONFIG_FILE.read_text())["car_odometry_node"]["ros__parameters"]

ODOMETRY_NUMBERS = {
    "wheel_radius": "Wheel radius in meters",
    "wheelbase": "Wheelbase in meters",
    "track_width": "Track width in meters",
    "encoder_offset": "Steering encoder offset in degrees",
    "max_steering_angle": "Maximum steering angle in degrees",
    "max_rpm": "Maximum motor RPM",
    "publish_rate": "Odometry publish rate in Hz",
}
ODOMETRY_NAMES = {
    "frame_id": "Odometry frame ID",
    "child_frame_id": "Base link frame ID",
}


def number(argument):
    """Read a launch argument as a float, so whole numbers like 50 work too."""
    return ParameterValue(LaunchConfiguration(argument), value_type=float)


def generate_launch_description():
    return LaunchDescription(
        [
            # Declare launch arguments for odometry
            *[
                DeclareLaunchArgument(
                    name, default_value=str(CAR_PARAMS[name]), description=description
                )
                for name, description in {**ODOMETRY_NUMBERS, **ODOMETRY_NAMES}.items()
            ],
            # Declare launch arguments for cmd_vel filter
            DeclareLaunchArgument(
                "cmd_vel_filter_rate",
                default_value="20.0",
                description="CmdVel filter publish rate in Hz",
            ),
            DeclareLaunchArgument(
                "command_timeout",
                default_value="0.5",
                description="Stop the car after this many seconds without a cmd_vel",
            ),
            DeclareLaunchArgument(
                "input_cmd_vel_topic",
                default_value="/cmd_vel",
                description="Input cmd_vel topic",
            ),
            DeclareLaunchArgument(
                "output_cmd_vel_topic",
                default_value="/cmd_vel_filtered",
                description="Output filtered cmd_vel topic",
            ),
            # Odometry node
            Node(
                package="car_odometry",
                executable="odometry_node.py",
                name="car_odometry_node",
                output="screen",
                parameters=[
                    str(CONFIG_FILE),
                    {name: number(name) for name in ODOMETRY_NUMBERS},
                    {name: LaunchConfiguration(name) for name in ODOMETRY_NAMES},
                ],
                remappings=[
                    ("car_state", "/car/car_state"),
                    ("car_config", "/car/config"),
                    ("odom", "/car/odom"),
                    ("odom_twist", "/car/odom_twist"),
                ],
            ),
            # CmdVel filter node
            Node(
                package="car_odometry",
                executable="cmd_vel_filter.py",
                name="cmd_vel_filter",
                output="screen",
                parameters=[
                    {
                        "publish_rate": number("cmd_vel_filter_rate"),
                        "command_timeout": number("command_timeout"),
                    }
                ],
                remappings=[
                    ("/cmd_vel", LaunchConfiguration("input_cmd_vel_topic")),
                    ("/cmd_vel_filtered", LaunchConfiguration("output_cmd_vel_topic")),
                ],
            ),
        ]
    )
