rosrider_joy (fork of ros2/teleop_twist_joy 2.6.5)
=====================

# Overview
The purpose of this package is to provide a generic facility for tele-operating Twist-based ROS 2 robots with a standard joystick.
It converts joy messages to velocity commands.

This node provides no rate limiting or autorepeat functionality.
It is expected that you take advantage of the features built into [joy](https://index.ros.org/p/joy/github-ros-drivers-joystick_drivers) for this.

## Executables
The package comes with the `teleop_node` that republishes `sensor_msgs/msg/Joy` messages as scaled `geometry_msgs/msg/Twist` messages.
The message type can be changed to `geometry_msgs/msg/TwistStamped` by the `publish_stamped_twist` parameter.

## Subscribed Topics
- `joy (sensor_msgs/msg/Joy)`
  - Joystick messages to be translated to velocity commands.

- each topic in `rumble_topics` `(rosrider_interfaces/msg/Rumble)`
  - Vibration requests from the robots.

## Published Topics
- each topic in `cmd_vel_topics` (default `cmd_vel`) `(geometry_msgs/msg/Twist or geometry_msgs/msg/TwistStamped)`
  - Command velocity messages arising from Joystick commands. Only the active robot's topic is driven.

- `joy/set_feedback (sensor_msgs/msg/JoyFeedback)`
  - Rumble commands for `joy_node`.

## Parameters
- `require_enable_button (bool, default: true)`
  - Whether to require the enable button for enabling movement.

- `enable_button (int, default: 0)`
  - Joystick button to enable regular-speed movement.

- `enable_turbo_button (int, default: -1)`
  - Joystick button to enable high-speed movement (disabled when -1).

- `axis_linear.<axis>`
  - Joystick axis to use for linear movement control.
  - `axis_linear.x (int, default: 5)`
  - `axis_linear.y (int, default: -1)`
  - `axis_linear.z (int, default: -1)`

- `scale_linear.<axis>`
  - Scale to apply to joystick linear axis for regular-speed movement.
  - `scale_linear.x (double, default: 0.5)`
  - `scale_linear.y (double, default: 0.0)`
  - `scale_linear.z (double, default: 0.0)`

- `scale_linear_turbo.<axis>`
  - Scale to apply to joystick linear axis for high-speed movement.
  - `scale_linear_turbo.x (double, default: 1.0)`
  - `scale_linear_turbo.y (double, default: 0.0)`
  - `scale_linear_turbo.z (double, default: 0.0)`

- `axis_angular.<axis>`
  - Joystick axis to use for angular movement control.
  - `axis_angular.yaw (int, default: 2)`
  - `axis_angular.pitch (int, default: -1)`
  - `axis_angular.roll (int, default: -1)`

- `scale_angular.<axis>`
  - Scale to apply to joystick angular axis.
  - `scale_angular.yaw (double, default: 0.5)`
  - `scale_angular.pitch (double, default: 0.0)`
  - `scale_angular.roll (double, default: 0.0)`

- `scale_angular_turbo.<axis>`
  - Scale to apply to joystick angular axis for high-speed movement.
  - `scale_angular_turbo.yaw (double, default: 1.0)`
  - `scale_angular_turbo.pitch (double, default: 0.0)`
  - `scale_angular_turbo.roll (double, default: 0.0)`

- `inverted_reverse (bool, default: false)`
  - Whether to invert turning left-right while reversing (useful for differential wheeled robots).

- `publish_stamped_twist (bool, default: false)`
  - Whether to publish `geometry_msgs/msg/TwistStamped` for command velocity messages.

- `frame (string, default: 'rosrider_joy')`
  - Frame name used for the header of TwistStamped messages.

- `cmd_vel_topics (string[], default: ['cmd_vel'])`
  - Velocity topics, one per robot. The first one is driven at start.

- `switch_robot_button (int, default: -1)`
  - Releasing this button drives the next topic in `cmd_vel_topics`, after sending a stop to the current one.
    The switch is ignored if another button of `unlock_buttons` was pressed while it was held. Disabled when -1.

- `unlock_buttons (int[], default: [])`
  - Pressing all of these together toggles unlocked mode, in which the sticks drive without the enable button.
    While unlocked, commands are published only while a stick is off centre, plus one stop when it returns. Disabled when empty.

- `rumble_topics (string[], default: [])`
  - One `rosrider_interfaces/msg/Rumble` topic per robot, in the same order as `cmd_vel_topics`.
    Requests are played on the joystick (through `joy/set_feedback`) only from the robot being driven.

- `rumble_events (bool, default: true)`
  - Vibrate on unlock (one long buzz), lock (one short buzz) and robot switch (one pulse per list position).


# Usage

## Install
Build from source with `colcon build --packages-select rosrider_joy`.

## Run
A launch file has been provided which has three arguments which can be changed in the terminal or via your own launch file.
To configure the node to match your joystick a config file can be used.
This package ships `f710` (Logitech F710 in DirectInput mode), which is the default, and `ps4`
(Sony PS4 controller, USB or Bluetooth):
````
ros2 launch rosrider_joy teleop-launch.py
ros2 launch rosrider_joy teleop-launch.py joy_config:=ps4
````

__Note:__ this launch file also launches the `joy` node so do not run it separately.


## Arguments
- `joy_config (string, default: 'f710')`
  - Config file to use
- `joy_dev (string, default: '0')`
  - Joystick device to use
- `config_filepath (string, default: '/opt/ros/<rosdistro>/share/rosrider_joy/config/' + LaunchConfig('joy_config') + '.config.yaml')`
  - Path to config files
- `publish_stamped_twist (bool, default: false)`
  - Whether to publish `geometry_msgs/msg/TwistStamped` for command velocity messages.
