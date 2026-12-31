#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def number(argument):
    """Read a launch argument as a float, so whole numbers like 50 work too."""
    return ParameterValue(LaunchConfiguration(argument), value_type=float)


def generate_launch_description():
    return LaunchDescription(
        [
            # Declare launch arguments
            DeclareLaunchArgument(
                "publish_rate",
                default_value="20.0",
                description="CmdVel filter publish rate in Hz",
            ),
            DeclareLaunchArgument(
                "command_timeout",
                default_value="0.5",
                description="Stop the car after this many seconds without a cmd_vel",
            ),
            DeclareLaunchArgument(
                "input_topic",
                default_value="/cmd_vel",
                description="Input cmd_vel topic",
            ),
            DeclareLaunchArgument(
                "output_topic",
                default_value="/cmd_vel_filtered",
                description="Output filtered cmd_vel topic",
            ),
            # CmdVel filter node
            Node(
                package="car_odometry",
                executable="cmd_vel_filter.py",
                name="cmd_vel_filter",
                output="screen",
                parameters=[
                    {
                        "publish_rate": number("publish_rate"),
                        "command_timeout": number("command_timeout"),
                    }
                ],
                remappings=[
                    ("/cmd_vel", LaunchConfiguration("input_topic")),
                    ("/cmd_vel_filtered", LaunchConfiguration("output_topic")),
                ],
            ),
        ]
    )
