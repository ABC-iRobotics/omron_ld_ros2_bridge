

# Dev. info.
Developer InformationDeveloper: József Bozsik
Institution: Óbudai Egyetem (Obuda University)
Project: omron_ld_ros2_bridge 
Email:bozsikjozsef003@gmail.com
 
# omron_bridge
A ROS 2 bridge node that connects an Omron LD-90x mobile robot to the ROS 2
navigation stack via the robot's ARCL TCP interface. It translates RViz goals,
/cmd_vel, and nav_msgs/Path messages into ARCL commands, and publishes live
robot pose into the TF tree.

Badges:
  - ROS 2: Jazzy
  - Python: 3.10+
  - License: Apache License

--------------------------------------------------------------------------------

## Features

- TF publishing — dynamic `map -> base_link` from telemetry, static
  `base_link -> laser_frame` for LiDAR mount.
- RViz integration — `Publish Point`, `2D Goal Pose`, and `2D Pose Estimate`
  mapped to ARCL `gotoPoint` / `localizeToPoint`.
- Teleop bridge — `/cmd_vel` (Twist) emulated with a 400 mm look-ahead
  `gotoPoint` loop.
- Waypoint navigation — `/omron_waypoints` (Path) packed into a single ARCL
  `path` command.
- Telemetry thread — continuous polling of position, battery, status, and
  temperature.

--------------------------------------------------------------------------------

## Requirements

- Ubuntu 22.04 + ROS 2 Jazzy (or newer)
- Python 3.10+
- Omron LD-90x with ARCL enabled, reachable on TCP :7171
- ROS 2 deps: rclpy, geometry_msgs, nav_msgs, tf2_ros

--------------------------------------------------------------------------------

## Installation

    git clone https://github.com/ABC-iRobotics/omron_ld_ros2_bridge.git
    cd omron_bridge

Drop `omron_bridge.py` into a ROS 2 Python package, or run it standalone.

--------------------------------------------------------------------------------

## Configuration

Edit the constants in `OmronFullBridge.__init__`:

  Variable        Default        Description
  --------        -------        -----------
  robot_ip        10.8.9.130     Robot IP address
  robot_port      7171           ARCL TCP port
  robot_password  omron          ARCL password
  offset_x        19537          Map X offset (mm)
  offset_y        1177           Map Y offset (mm)

LiDAR mount (LD-90x default): x = 0.187 m, z = 0.190 m.
Adjust in `publish_static_transforms()` if needed.

--------------------------------------------------------------------------------

## Usage

Standalone:
    python3 omron_bridge.py

As a ROS 2 node:
    ros2 run <your_package> omron_full_bridge

In RViz, set Fixed Frame to `map` and use the standard navigation tools.

--------------------------------------------------------------------------------

## Topics

  Direction  Topic                Type
  ---------  -----                ----
  Sub        /clicked_point       geometry_msgs/PointStamped
  Sub        /goal_pose           geometry_msgs/PoseStamped
  Sub        /initialpose         geometry_msgs/PoseWithCovarianceStamped
  Sub        /cmd_vel             geometry_msgs/Twist
  Sub        /omron_waypoints     nav_msgs/Path
  TF         map -> base_link     dynamic
  TF         base_link -> laser_frame   static

--------------------------------------------------------------------------------

## Coordinate Transform

    x_ros   = (y_omron - offset_y) / 1000
    y_ros   = (x_omron - offset_x) / -1000
    yaw_ros = th_omron - 90 degrees

Omron uses millimeters; ROS uses meters. Axes are swapped and the heading is
rotated by 90 degrees.

--------------------------------------------------------------------------------

## Known Limitations

- /cmd_vel is emulated via repeated `gotoPoint` calls — not true continuous
  velocity control.
- Each ARCL command opens a new TCP connection; a persistent session would
  reduce latency.
- The constructor defines the emulation timer twice (0.2 s and 0.5 s); only
  the second one is kept active.
- Credentials and offsets are hard-coded — move to ROS 2 parameters for
  production.

--------------------------------------------------------------------------------

## Roadmap

  [ ] Persistent ARCL session
  [ ] ROS 2 parameter / YAML config
  [ ] Proper velocity controller (replace look-ahead emulation)
  [ ] Unit tests and CI

--------------------------------------------------------------------------------

## Contributing

Pull requests are welcome. For major changes, please open an issue first to
discuss what you would like to change.

--------------------------------------------------------------------------------

## License

Released under the Apache License