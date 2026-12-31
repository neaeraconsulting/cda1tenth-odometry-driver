#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from car_state_msg.msg import CarState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist, TransformStamped
from car_config_msg.msg import CarConfig
from tf2_ros import TransformBroadcaster
import math
import signal
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy


def _positive(value):
    return math.isfinite(value) and value > 0


def _not_negative(value):
    return math.isfinite(value) and value >= 0


# What each parameter accepts. These values are also sent to the car.
PARAMETER_LIMITS = {
    "wheel_radius": (_positive, "greater than 0"),
    "wheelbase": (_positive, "greater than 0"),
    "track_width": (_not_negative, "0 or more"),
    "publish_rate": (_positive, "greater than 0"),
    "state_timeout": (_positive, "greater than 0"),
    "velocity_threshold": (_not_negative, "0 or more"),
    "angular_threshold": (_not_negative, "0 or more"),
    "gyro_offset_limit": (_not_negative, "0 or more"),
    "encoder_offset": (lambda value: abs(value) <= 360, "between -360 and 360"),
    "max_steering_angle": (_not_negative, "0 or more"),
    "max_rpm": (_not_negative, "0 or more"),
    "debug_log_frequency": (_not_negative, "0 or more"),
}

# Wheels slower than this count as stopped. The firmware measures RPM from encoder
# ticks, and one tick between readings already shows as about 0.7 RPM.
STOPPED_RPM = 1.5

# Average the gyro over this long to learn its offset (seconds)
GYRO_OFFSET_WINDOW = 1.0

# Diagonal entries of the 6x6 covariance matrices
POSITION_COVARIANCE = {"xx": 0, "yy": 7, "zz": 14, "roll": 21, "pitch": 28, "yaw": 35}
VELOCITY_COVARIANCE = {"vx": 0, "vy": 7, "vz": 14, "wx": 21, "wy": 28, "wz": 35}


def parameter_error(name, value):
    """Return why a value cannot be used, or None if it can."""
    if name in PARAMETER_LIMITS:
        is_valid, requirement = PARAMETER_LIMITS[name]
        if not is_valid(value):
            return f"{name} must be {requirement}, got {value}"
    return None


class CarOdometryNode(Node):
    def __init__(self):
        super().__init__("car_odometry_node")

        # Declare parameters - Physical robot parameters
        self.declare_parameter("wheel_radius", 0.0325)
        self.declare_parameter("wheelbase", 0.185)
        self.declare_parameter("track_width", 0.15)
        self.declare_parameter("publish_rate", 50.0)
        self.declare_parameter("frame_id", "odom")
        self.declare_parameter("child_frame_id", "base_link")

        # Stop publishing when no car state has arrived for this long (seconds)
        self.declare_parameter("state_timeout", 0.5)

        # Velocity filtering parameters
        self.declare_parameter("velocity_threshold", 0.001)  # 1 mm/s
        self.declare_parameter("angular_threshold", 0.001)  # ~0.06 degrees/s

        # A gyro reads a small rate even at rest. While the wheels are stopped, readings
        # below this (rad/s) are treated as that offset. 0 turns the correction off.
        self.declare_parameter("gyro_offset_limit", 0.06)

        # Control parameters
        self.declare_parameter(
            "encoder_offset", 187.5
        )  # Steering encoder offset in degrees (0-360)
        self.declare_parameter(
            "max_steering_angle", 30.0
        )  # Maximum steering angle in degrees
        self.declare_parameter("max_rpm", 300.0)  # Maximum motor RPM

        # Debug parameters
        self.declare_parameter("debug_log_frequency", 50)  # Log every Nth message

        for name in PARAMETER_LIMITS:
            error = parameter_error(name, self.get_parameter(name).value)
            if error:
                raise ValueError(error)

        # Get parameters
        self.wheel_radius = self.get_parameter("wheel_radius").value
        self.wheelbase = self.get_parameter("wheelbase").value
        self.track_width = self.get_parameter("track_width").value
        self.publish_rate = self.get_parameter("publish_rate").value
        self.frame_id = self.get_parameter("frame_id").value
        self.child_frame_id = self.get_parameter("child_frame_id").value
        self.state_timeout = self.get_parameter("state_timeout").value

        # Velocity filtering parameters
        self.velocity_threshold = self.get_parameter("velocity_threshold").value
        self.angular_threshold = self.get_parameter("angular_threshold").value
        self.gyro_offset_limit = self.get_parameter("gyro_offset_limit").value
        self.reset_gyro_offset()

        # Control parameters
        self.encoder_offset = self.get_parameter("encoder_offset").value
        self.max_steering_angle = self.get_parameter("max_steering_angle").value
        self.max_rpm = self.get_parameter("max_rpm").value

        # Debug parameters
        self.debug_log_frequency = self.get_parameter("debug_log_frequency").value
        self.debug_counter = 0

        # Initialize odometry state
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.last_time = self.get_clock().now()

        # Latest sensor data (None means there is no current data). A steady clock
        # keeps the timeout working when the system time is adjusted.
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.latest_car_state = None
        self.latest_car_state_time = None

        # Create QoS profile for reliable communication
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            depth=10,
        )

        # Create publishers
        self.odom_publisher = self.create_publisher(Odometry, "odom", 10)
        self.twist_publisher = self.create_publisher(Twist, "odom_twist", 10)
        self.car_config_publisher = self.create_publisher(CarConfig, "car_config", 10)

        # Create subscribers
        self.car_state_subscription = self.create_subscription(
            CarState, "car_state", self.car_state_callback, qos_profile
        )

        # Create timer for odometry publishing (fallback if no data received)
        timer_period = 1.0 / self.publish_rate
        self.timer = self.create_timer(timer_period, self.publish_odometry)

        # Create timer for car config publishing at 1 Hz
        self.config_timer = self.create_timer(1.0, self.publish_car_config)

        # Add parameter change callback for dynamic parameter updates
        self.add_on_set_parameters_callback(self.parameter_change_callback)

        # Initialize transform broadcaster
        self.tf_broadcaster = TransformBroadcaster(self)

        # Initialize odometry message
        self.odom_msg = Odometry()
        self.odom_msg.header.frame_id = self.frame_id
        self.odom_msg.child_frame_id = self.child_frame_id

        # Set covariance matrices
        self.set_covariance_matrices()

        self.get_logger().info("Car Odometry Node started")
        self.get_logger().info(f"Wheel radius: {self.wheel_radius:.3f} m")
        self.get_logger().info(f"Wheelbase: {self.wheelbase:.3f} m")
        self.get_logger().info(f"Track width: {self.track_width:.3f} m")
        self.get_logger().info(f"Encoder offset: {self.encoder_offset:.1f} deg")
        self.get_logger().info(f"Max steering angle: {self.max_steering_angle:.1f} deg")
        self.get_logger().info(f"Max RPM: {self.max_rpm:.1f}")

    def parameter_change_callback(self, params):
        """Handle parameter changes at runtime."""
        # Check everything first, so a rejected request changes nothing.
        for param in params:
            error = parameter_error(param.name, param.value)
            if error:
                self.get_logger().error(error)
                return SetParametersResult(successful=False, reason=error)

        for param in params:
            if param.name in PARAMETER_LIMITS or param.name in ("frame_id", "child_frame_id"):
                setattr(self, param.name, param.value)
                self.get_logger().info(f"Updated {param.name} to {param.value}")

            if param.name == "publish_rate":
                self.destroy_timer(self.timer)
                self.timer = self.create_timer(1.0 / param.value, self.publish_odometry)
            elif param.name == "gyro_offset_limit":
                self.reset_gyro_offset()
            elif param.name == "frame_id":
                self.odom_msg.header.frame_id = param.value
            elif param.name == "child_frame_id":
                self.odom_msg.child_frame_id = param.value

        return SetParametersResult(successful=True)

    def car_state_callback(self, msg):
        measurements = (msg.right_motor_rpm, msg.left_motor_rpm, msg.gyro_z)
        if not all(math.isfinite(value) for value in measurements):
            self.get_logger().warn(
                "Ignoring an invalid car state", throttle_duration_sec=1.0
            )
            return

        if not self.has_current_car_state():
            # Nothing was measured during the gap, so do not count it as travel.
            self.last_time = self.get_clock().now()
            self.parked_readings = []
        self.latest_car_state = msg
        self.latest_car_state_time = self.steady_clock.now()
        self.learn_gyro_offset(msg)
        # Publish odometry immediately when new data arrives
        self.publish_odometry()

    def reset_gyro_offset(self):
        self.gyro_offset = 0.0
        self.parked_readings = []
        self.parked_since = None

    def is_parked(self, msg):
        """Return whether the wheels are stopped and nothing is turning the car."""
        return (
            abs(msg.right_motor_rpm) < STOPPED_RPM
            and abs(msg.left_motor_rpm) < STOPPED_RPM
            and abs(msg.gyro_z) < self.gyro_offset_limit
        )

    def learn_gyro_offset(self, msg):
        """Average the gyro while parked. Repeats, because the offset changes slowly."""
        if not self.is_parked(msg):
            self.parked_readings = []
            return

        if not self.parked_readings:
            self.parked_since = self.latest_car_state_time
        self.parked_readings.append(msg.gyro_z)

        parked_for = (self.latest_car_state_time - self.parked_since).nanoseconds / 1e9
        if parked_for >= GYRO_OFFSET_WINDOW:
            self.gyro_offset = sum(self.parked_readings) / len(self.parked_readings)
            self.parked_readings = []

    def has_current_car_state(self):
        if self.latest_car_state is None:
            return False
        age = (self.steady_clock.now() - self.latest_car_state_time).nanoseconds / 1e9
        if age > self.state_timeout:
            self.get_logger().warn(
                f"No car state for {age:.1f} s, odometry is paused until it returns"
            )
            self.latest_car_state = None
            return False
        return True

    def set_covariance_matrices(self):
        for group, indices, matrix in (
            ("position_covariance", POSITION_COVARIANCE, self.odom_msg.pose.covariance),
            ("velocity_covariance", VELOCITY_COVARIANCE, self.odom_msg.twist.covariance),
        ):
            for axis, index in indices.items():
                matrix[index] = self.declare_parameter(
                    f"{group}.{axis}", 0.1, ParameterDescriptor(read_only=True)
                ).value

    def publish_odometry(self):
        if not self.has_current_car_state():
            return  # Don't publish if we don't have sensor data

        current_time = self.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds / 1e9

        if dt <= 0.0 or dt > 1.0:  # Avoid division by zero and large time jumps
            self.last_time = current_time
            return

        # Calculate velocities from motor data
        right_rpm = self.latest_car_state.right_motor_rpm
        left_rpm = self.latest_car_state.left_motor_rpm

        # Convert RPM to linear velocities (m/s)
        right_velocity = (right_rpm / 60.0) * 2.0 * math.pi * self.wheel_radius
        left_velocity = (left_rpm / 60.0) * 2.0 * math.pi * self.wheel_radius

        # Calculate linear and angular velocities
        linear_velocity = (right_velocity + left_velocity) / 2.0

        # Use IMU for angular velocity (more accurate than wheel difference)
        if self.is_parked(self.latest_car_state):
            angular_velocity = 0.0
        else:
            angular_velocity = self.latest_car_state.gyro_z - self.gyro_offset

        # Apply velocity thresholds to prevent drift (from parameters)
        if abs(linear_velocity) < self.velocity_threshold:
            linear_velocity = 0.0
        if abs(angular_velocity) < self.angular_threshold:
            angular_velocity = 0.0

        # Update position using integration
        self.x += linear_velocity * math.cos(self.theta) * dt
        self.y += linear_velocity * math.sin(self.theta) * dt
        self.theta += angular_velocity * dt

        # Normalize angle
        while self.theta > math.pi:
            self.theta -= 2.0 * math.pi
        while self.theta < -math.pi:
            self.theta += 2.0 * math.pi

        # Fill odometry message
        self.odom_msg.header.stamp = current_time.to_msg()

        # Position
        self.odom_msg.pose.pose.position.x = self.x
        self.odom_msg.pose.pose.position.y = self.y
        self.odom_msg.pose.pose.position.z = 0.0

        # Orientation (convert from yaw to quaternion)
        self.odom_msg.pose.pose.orientation.x = 0.0
        self.odom_msg.pose.pose.orientation.y = 0.0
        self.odom_msg.pose.pose.orientation.z = math.sin(self.theta / 2.0)
        self.odom_msg.pose.pose.orientation.w = math.cos(self.theta / 2.0)

        # Linear velocity
        self.odom_msg.twist.twist.linear.x = linear_velocity
        self.odom_msg.twist.twist.linear.y = 0.0
        self.odom_msg.twist.twist.linear.z = 0.0

        # Angular velocity
        self.odom_msg.twist.twist.angular.x = 0.0
        self.odom_msg.twist.twist.angular.y = 0.0
        self.odom_msg.twist.twist.angular.z = angular_velocity

        # Publish odometry
        self.odom_publisher.publish(self.odom_msg)

        # Publish twist for debugging
        twist_msg = Twist()
        twist_msg.linear.x = linear_velocity
        twist_msg.angular.z = angular_velocity
        self.twist_publisher.publish(twist_msg)

        # Publish transform
        self.publish_transform(current_time)

        # Debug logging (frequency from parameter)
        self.debug_counter += 1
        if self.debug_log_frequency and self.debug_counter % self.debug_log_frequency == 0:
            self.get_logger().info(
                f"Odometry: x={self.x:.3f}, y={self.y:.3f}, theta={self.theta:.3f}, "
                f"vx={linear_velocity:.3f}, wz={angular_velocity:.3f}, dt={dt:.3f}, "
                f"RPM: R={right_rpm:.1f}, L={left_rpm:.1f}"
            )

        self.last_time = current_time

    def publish_transform(self, time):
        transform = TransformStamped()

        transform.header.stamp = time.to_msg()
        transform.header.frame_id = self.frame_id
        transform.child_frame_id = self.child_frame_id

        transform.transform.translation.x = self.x
        transform.transform.translation.y = self.y
        transform.transform.translation.z = 0.0

        transform.transform.rotation.x = 0.0
        transform.transform.rotation.y = 0.0
        transform.transform.rotation.z = math.sin(self.theta / 2.0)
        transform.transform.rotation.w = math.cos(self.theta / 2.0)

        self.tf_broadcaster.sendTransform(transform)

    def publish_car_config(self):
        """Publish car configuration at 1 Hz based on parameters."""
        config_msg = CarConfig()

        # Physical parameters
        config_msg.wheelbase = self.wheelbase
        config_msg.track_width = self.track_width
        config_msg.wheel_radius = self.wheel_radius

        # Encoder configuration and control limits from parameters
        config_msg.encoder_offset = self.encoder_offset
        config_msg.max_steering_angle = self.max_steering_angle
        config_msg.max_rpm = self.max_rpm

        self.car_config_publisher.publish(config_msg)


def main(args=None):
    rclpy.init(args=args)
    node = CarOdometryNode()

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
