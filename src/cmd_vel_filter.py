#!/usr/bin/env python3

import math
import signal

import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class CmdVelFilter(Node):
    def __init__(self):
        super().__init__("cmd_vel_filter")

        self.publish_rate_hz = self.declare_positive("publish_rate", 20.0)
        # The car keeps moving on repeated commands, so stop repeating a command
        # once its source has been silent for this long (seconds).
        self.command_timeout = self.declare_positive("command_timeout", 0.5)

        # Latest command (None means stop) and when it arrived. A steady clock
        # keeps the timeout working when the system time is adjusted.
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.latest_cmd = None
        self.latest_cmd_time = None

        # Subscriber and publisher
        self.subscriber = self.create_subscription(
            Twist, "/cmd_vel", self.cmd_vel_callback, 10
        )
        self.publisher = self.create_publisher(Twist, "/cmd_vel_filtered", 10)

        # Timer for publishing at a constant rate
        self.timer = self.create_timer(1.0 / self.publish_rate_hz, self.publish_loop)

        self.get_logger().info(
            f"CmdVelFilter running at constant {self.publish_rate_hz:g} Hz, "
            f"command timeout {self.command_timeout:g} s"
        )

    def declare_positive(self, name, default):
        value = self.declare_parameter(
            name, default, ParameterDescriptor(read_only=True)
        ).value
        if not (math.isfinite(value) and value > 0.0):
            raise ValueError(f"{name} must be greater than 0, got {value}")
        return value

    def cmd_vel_callback(self, msg: Twist):
        """Process incoming /cmd_vel messages."""
        if not (math.isfinite(msg.linear.x) and math.isfinite(msg.angular.z)):
            self.get_logger().error("Received an invalid cmd_vel, stopping the car")
            self.latest_cmd = None
            return
        self.latest_cmd = msg
        self.latest_cmd_time = self.steady_clock.now()

    def publish_loop(self):
        """Publish the latest command, or zero if there is no current one."""
        if self.latest_cmd is not None:
            age = (self.steady_clock.now() - self.latest_cmd_time).nanoseconds / 1e9
            if age > self.command_timeout:
                self.get_logger().warn(f"No cmd_vel for {age:.1f} s, stopping the car")
                self.latest_cmd = None

        self.publisher.publish(self.latest_cmd or Twist())


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        # A signal can shut ROS down just before rclpy uses it, which raises RCLError.
        if rclpy.ok():
            raise
    finally:
        # Ctrl-C on ros2 launch arrives twice. Do not let the second interrupt cleanup.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
