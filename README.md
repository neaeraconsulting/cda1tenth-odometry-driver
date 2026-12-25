# car_odometry

ROS2 package for odometry calculation and velocity command filtering for car-like robots.

## Overview

This package provides two nodes:

- **odometry_node**: Calculates odometry from motor RPM and IMU data, publishes odometry messages and TF transforms
- **cmd_vel_filter**: Filters and republishes velocity commands at a constant rate

## Installation

### Dependencies

```bash
sudo apt install ros-humble-sensor-msgs ros-humble-nav-msgs ros-humble-geometry-msgs
sudo apt install ros-humble-tf2-ros ros-humble-tf2-geometry-msgs
sudo apt install ros-humble-ament-cmake-python
```

### Build

Run these from your workspace root, with this repository cloned into `src/`.

```bash
# Build message dependencies first. colcon does not look for packages inside
# another package, so point it at extra_packages.
colcon build --base-paths src/cda1tenth-odometry-driver/extra_packages
source install/setup.bash

# Build this package
colcon build --packages-select car_odometry
source install/setup.bash
```

### Test

```bash
colcon build --packages-select car_odometry --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
cd src/cda1tenth-odometry-driver && python3 -m pytest test
```

## Usage

### Launch both nodes

```bash
ros2 launch car_odometry car_system.launch.py
```

### Launch individual nodes

```bash
# Odometry node only
ros2 launch car_odometry car_odometry.launch.py

# Cmd vel filter only
ros2 launch car_odometry cmd_vel_filter.launch.py
```

### Run nodes directly

```bash
# Without a launch file the odometry node needs these remappings to reach the car
ros2 run car_odometry odometry_node.py --ros-args -r car_state:=/car/car_state -r car_config:=/car/config
ros2 run car_odometry cmd_vel_filter.py
```

## Topics

### Subscribed

- `/car/car_state` (car_state_msg/CarState): Motor RPM and IMU data
- `/cmd_vel` (geometry_msgs/Twist): Input velocity commands (cmd_vel_filter only)

### Published

- `/car/odom` (nav_msgs/Odometry): Calculated odometry
- `/car/odom_twist` (geometry_msgs/Twist): Linear and angular velocities
- `/car/config` (car_config_msg/CarConfig): Car configuration (1 Hz)
- `/cmd_vel_filtered` (geometry_msgs/Twist): Filtered velocity commands at 20 Hz
- TF: `odom` → `base_link`

## Stopping and Missing Data

- **No commands**: `cmd_vel_filter` repeats the latest `/cmd_vel` until none has arrived for `command_timeout` seconds, then publishes zero so the car stops. Whatever drives the car must publish at least that often. With `teleop_twist_keyboard`, hold the key down.
- **Invalid commands**: a NaN or infinite command stops the car.
- **No car state**: `odometry_node` stops publishing odometry and TF after `state_timeout` seconds without a car state, and continues from the same position when data returns. Movement during the gap is not measured.

## Heading and Gyro Offset

A gyro reads a small rate even at rest, typically up to about 1°/s on this sensor. `odometry_node` corrects for it:

- **While parked** (wheels stopped and the gyro below `gyro_offset_limit`), the heading is held and the offset is measured again every second.
- **While moving**, the last measured offset is subtracted. Leave the car still for a second or two after starting the node, so there is a measurement before the first drive.

Turning a parked car by hand is still measured, unless it is slower than `gyro_offset_limit` (about 3.4°/s). If the heading drifts while parked, compare `gyro_z` in `/car/car_state` with the limit: an offset above it is not corrected.

## Parameters

The launch files read `config/car_params.yaml`. Put per-car calibration such as `encoder_offset` there, and rebuild. Launch arguments override the file, for example `encoder_offset:=190.5`.

Values that cannot work, such as a zero `wheel_radius` or a negative `max_rpm`, are rejected.

### odometry_node

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `wheel_radius` | double | 0.0325 | Wheel radius (meters) |
| `wheelbase` | double | 0.185 | Distance between front and rear axles (meters) |
| `track_width` | double | 0.15 | Distance between left and right wheels (meters) |
| `encoder_offset` | double | 187.5 | Steering encoder offset (degrees) |
| `max_steering_angle` | double | 30.0 | Maximum steering angle (degrees) |
| `max_rpm` | double | 300.0 | Maximum motor RPM |
| `velocity_threshold` | double | 0.001 | Minimum linear velocity (m/s) |
| `angular_threshold` | double | 0.001 | Minimum angular velocity (rad/s) |
| `gyro_offset_limit` | double | 0.06 | Largest gyro reading treated as offset while the wheels are stopped (rad/s), 0 to disable |
| `publish_rate` | double | 50.0 | Odometry publishing rate (Hz) |
| `frame_id` | string | "odom" | Odometry frame ID |
| `child_frame_id` | string | "base_link" | Base link frame ID |
| `state_timeout` | double | 0.5 | Pause odometry after this long without a car state (s) |
| `debug_log_frequency` | int | 50 | Log every Nth odometry message, 0 to disable |
| `position_covariance.*` | double | 0.1 | Variances `xx`, `yy`, `zz`, `roll`, `pitch`, `yaw` (startup only) |
| `velocity_covariance.*` | double | 0.1 | Variances `vx`, `vy`, `vz`, `wx`, `wy`, `wz` (startup only) |

### cmd_vel_filter

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `publish_rate` | double | 20.0 | Publishing rate (Hz, startup only) |
| `command_timeout` | double | 0.5 | Stop the car after this long without a command (s, startup only) |

## License

Apache 2.0
