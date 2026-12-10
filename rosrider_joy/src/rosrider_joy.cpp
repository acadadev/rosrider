/**
Software License Agreement (BSD)

\authors   Mike Purvis <mpurvis@clearpathrobotics.com>
\copyright Copyright (c) 2014, Clearpath Robotics, Inc., All rights reserved.

Redistribution and use in source and binary forms, with or without modification, are permitted provided that
the following conditions are met:
 * Redistributions of source code must retain the above copyright notice, this list of conditions and the
   following disclaimer.
 * Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the
   following disclaimer in the documentation and/or other materials provided with the distribution.
 * Neither the name of Clearpath Robotics nor the names of its contributors may be used to endorse or promote
   products derived from this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WAR-
RANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, IN-
DIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT
OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*/

#include <algorithm>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "rcutils/logging_macros.h"

#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <rosrider_interfaces/msg/rumble.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <sensor_msgs/msg/joy_feedback.hpp>

#include "rosrider_joy/rosrider_joy.hpp"

#define ROS_INFO_NAMED RCUTILS_LOG_INFO_NAMED
#define ROS_INFO_COND_NAMED RCUTILS_LOG_INFO_EXPRESSION_NAMED
#define ROS_WARN_NAMED RCUTILS_LOG_WARN_NAMED

namespace rosrider_joy
{

/**
 * Internal members of class. This is the pimpl idiom, and allows more flexibility in adding
 * parameters later without breaking ABI compatibility, for robots which link RosriderJoy
 * directly into base nodes.
 */
struct RosriderJoy::Impl
{
  void joyCallback(const sensor_msgs::msg::Joy::SharedPtr joy);
  void sendCmdVelMsg(const sensor_msgs::msg::Joy::SharedPtr, const std::string & which_map);
  void fillCmdVelMsg(
    const sensor_msgs::msg::Joy::SharedPtr, const std::string & which_map,
    geometry_msgs::msg::Twist * cmd_vel_msg);
  void sendStopMsg(size_t robot);
  void handleUnlockCombo(const sensor_msgs::msg::Joy::SharedPtr joy_msg);
  void handleSwitchButton(const sensor_msgs::msg::Joy::SharedPtr joy_msg);
  bool sticksActive(const sensor_msgs::msg::Joy::SharedPtr joy_msg) const;
  void playRumble(double intensity, int pulses, double on_sec, double off_sec);
  void rumbleTick();
  void sendRumble(double intensity);

  rclcpp::Node * node;

  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub;
  // One publisher per robot, indexed like cmd_vel_topics; only active_robot is driven.
  std::vector<rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr> cmd_vel_pubs;
  std::vector<rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr> cmd_vel_stamped_pubs;
  rclcpp::Clock::SharedPtr clock;

  std::vector<std::string> cmd_vel_topics;
  size_t active_robot = 0;

  // Pressing every button in unlock_buttons at once toggles unlocked mode: the sticks drive
  // without holding enable_button. Pressing them all again locks it.
  std::vector<int64_t> unlock_buttons;
  bool unlocked = false;
  bool unlock_combo_was_down = false;

  // Releasing switch_robot_button moves to the next topic in cmd_vel_topics, unless another
  // unlock button was pressed while it was held (then it was part of the unlock combo).
  int64_t switch_robot_button;
  bool switch_was_down = false;
  bool switch_cancelled = false;

  // Vibration. joy_node plays each joy/set_feedback message for 1 s at the given intensity,
  // so a pattern is a list of (intensity, seconds) steps: long buzzes are re-sent, and a 0
  // ends a buzz early.
  rclcpp::Publisher<sensor_msgs::msg::JoyFeedback>::SharedPtr rumble_pub;
  std::vector<rclcpp::Subscription<rosrider_interfaces::msg::Rumble>::SharedPtr> rumble_subs;
  std::vector<std::string> rumble_topics;
  bool rumble_events;  // buzz on unlock, lock and robot switch
  rclcpp::TimerBase::SharedPtr rumble_timer;
  std::deque<std::pair<double, double>> rumble_steps;
  std::chrono::steady_clock::time_point rumble_step_end;
  std::chrono::steady_clock::time_point rumble_last_sent;
  double rumble_level = 0.0;

  bool publish_stamped_twist;
  std::string frame_id;
  bool require_enable_button;
  int64_t enable_button;
  int64_t enable_turbo_button;

  bool inverted_reverse;

  std::map<std::string, int64_t> axis_linear_map;
  std::map<std::string, std::map<std::string, double>> scale_linear_map;

  std::map<std::string, int64_t> axis_angular_map;
  std::map<std::string, std::map<std::string, double>> scale_angular_map;

  bool sent_disable_msg;
};

/**
 * Constructs RosriderJoy.
 */
RosriderJoy::RosriderJoy(const rclcpp::NodeOptions & options)
: rclcpp::Node("rosrider_joy_node", options)
{
  pimpl_ = new Impl;
  pimpl_->node = this;

  pimpl_->clock = this->get_clock();

  pimpl_->publish_stamped_twist = this->declare_parameter("publish_stamped_twist", false);
  pimpl_->frame_id = this->declare_parameter("frame", "rosrider_joy");

  pimpl_->cmd_vel_topics = this->declare_parameter(
    "cmd_vel_topics", std::vector<std::string>{"cmd_vel"});
  if (pimpl_->cmd_vel_topics.empty()) {
    pimpl_->cmd_vel_topics.push_back("cmd_vel");
  }
  for (const auto & topic : pimpl_->cmd_vel_topics) {
    if (pimpl_->publish_stamped_twist) {
      pimpl_->cmd_vel_stamped_pubs.push_back(
        this->create_publisher<geometry_msgs::msg::TwistStamped>(topic, 10));
    } else {
      pimpl_->cmd_vel_pubs.push_back(
        this->create_publisher<geometry_msgs::msg::Twist>(topic, 10));
    }
  }

  pimpl_->unlock_buttons = this->declare_parameter(
    "unlock_buttons", std::vector<int64_t>{});
  pimpl_->switch_robot_button = this->declare_parameter("switch_robot_button", -1);

  pimpl_->rumble_events = this->declare_parameter("rumble_events", true);
  pimpl_->rumble_topics = this->declare_parameter(
    "rumble_topics", std::vector<std::string>{});
  pimpl_->rumble_pub = this->create_publisher<sensor_msgs::msg::JoyFeedback>(
    "joy/set_feedback", 10);
  for (size_t i = 0; i < pimpl_->rumble_topics.size(); ++i) {
    if (i >= pimpl_->cmd_vel_topics.size()) {
      RCUTILS_LOG_WARN_NAMED(
        "RosriderJoy", "Ignoring rumble topic %s: no cmd_vel topic at index %zu.",
        pimpl_->rumble_topics[i].c_str(), i);
      continue;
    }
    pimpl_->rumble_subs.push_back(
      this->create_subscription<rosrider_interfaces::msg::Rumble>(
        pimpl_->rumble_topics[i], rclcpp::QoS(10),
        [this, i](const rosrider_interfaces::msg::Rumble::SharedPtr msg) {
          // Only the robot being driven may shake the joystick.
          if (i == pimpl_->active_robot) {
            pimpl_->playRumble(msg->intensity, msg->pulses, msg->on_sec, msg->off_sec);
          }
        }));
  }
  pimpl_->joy_sub = this->create_subscription<sensor_msgs::msg::Joy>(
    "joy", rclcpp::QoS(10),
    std::bind(&RosriderJoy::Impl::joyCallback, this->pimpl_, std::placeholders::_1));

  pimpl_->require_enable_button = this->declare_parameter("require_enable_button", true);

  pimpl_->enable_button = this->declare_parameter("enable_button", 5);

  pimpl_->enable_turbo_button = this->declare_parameter("enable_turbo_button", -1);

  pimpl_->inverted_reverse = this->declare_parameter("inverted_reverse", false);

  std::map<std::string, int64_t> default_linear_map{
    {"x", 5L},
    {"y", -1L},
    {"z", -1L},
  };
  this->declare_parameters("axis_linear", default_linear_map);
  this->get_parameters("axis_linear", pimpl_->axis_linear_map);

  std::map<std::string, int64_t> default_angular_map{
    {"yaw", 2L},
    {"pitch", -1L},
    {"roll", -1L},
  };
  this->declare_parameters("axis_angular", default_angular_map);
  this->get_parameters("axis_angular", pimpl_->axis_angular_map);

  std::map<std::string, double> default_scale_linear_normal_map{
    {"x", 0.5},
    {"y", 0.0},
    {"z", 0.0},
  };
  this->declare_parameters("scale_linear", default_scale_linear_normal_map);
  this->get_parameters("scale_linear", pimpl_->scale_linear_map["normal"]);

  std::map<std::string, double> default_scale_linear_turbo_map{
    {"x", 1.0},
    {"y", 0.0},
    {"z", 0.0},
  };
  this->declare_parameters("scale_linear_turbo", default_scale_linear_turbo_map);
  this->get_parameters("scale_linear_turbo", pimpl_->scale_linear_map["turbo"]);

  std::map<std::string, double> default_scale_angular_normal_map{
    {"yaw", 0.5},
    {"pitch", 0.0},
    {"roll", 0.0},
  };
  this->declare_parameters("scale_angular", default_scale_angular_normal_map);
  this->get_parameters("scale_angular", pimpl_->scale_angular_map["normal"]);

  std::map<std::string, double> default_scale_angular_turbo_map{
    {"yaw", 1.0},
    {"pitch", 0.0},
    {"roll", 0.0},
  };
  this->declare_parameters("scale_angular_turbo", default_scale_angular_turbo_map);
  this->get_parameters("scale_angular_turbo", pimpl_->scale_angular_map["turbo"]);

  ROS_INFO_COND_NAMED(
    pimpl_->require_enable_button, "RosriderJoy",
    "Teleop enable button %" PRId64 ".", pimpl_->enable_button);
  ROS_INFO_COND_NAMED(
    pimpl_->enable_turbo_button >= 0, "RosriderJoy",
    "Turbo on button %" PRId64 ".", pimpl_->enable_turbo_button);
  ROS_INFO_COND_NAMED(
    pimpl_->inverted_reverse, "RosriderJoy", "%s", "Teleop enable inverted reverse.");
  ROS_INFO_COND_NAMED(
    !pimpl_->unlock_buttons.empty(), "RosriderJoy",
    "Unlock combo: %zu buttons pressed together.", pimpl_->unlock_buttons.size());
  ROS_INFO_COND_NAMED(
    pimpl_->switch_robot_button >= 0 && pimpl_->cmd_vel_topics.size() > 1, "RosriderJoy",
    "Switch robot on button %" PRId64 ".", pimpl_->switch_robot_button);
  ROS_INFO_NAMED(
    "RosriderJoy", "Driving %s (1 of %zu).",
    pimpl_->cmd_vel_topics[0].c_str(), pimpl_->cmd_vel_topics.size());

  for (std::map<std::string, int64_t>::iterator it = pimpl_->axis_linear_map.begin();
    it != pimpl_->axis_linear_map.end(); ++it)
  {
    ROS_INFO_COND_NAMED(
      it->second != -1L, "RosriderJoy", "Linear axis %s on %" PRId64 " at scale %f.",
      it->first.c_str(), it->second, pimpl_->scale_linear_map["normal"][it->first]);
    ROS_INFO_COND_NAMED(
      pimpl_->enable_turbo_button >= 0 && it->second != -1, "RosriderJoy",
      "Turbo for linear axis %s is scale %f.", it->first.c_str(),
      pimpl_->scale_linear_map["turbo"][it->first]);
  }

  for (std::map<std::string, int64_t>::iterator it = pimpl_->axis_angular_map.begin();
    it != pimpl_->axis_angular_map.end(); ++it)
  {
    ROS_INFO_COND_NAMED(
      it->second != -1L, "RosriderJoy", "Angular axis %s on %" PRId64 " at scale %f.",
      it->first.c_str(), it->second, pimpl_->scale_angular_map["normal"][it->first]);
    ROS_INFO_COND_NAMED(
      pimpl_->enable_turbo_button >= 0 && it->second != -1, "RosriderJoy",
      "Turbo for angular axis %s is scale %f.", it->first.c_str(),
      pimpl_->scale_angular_map["turbo"][it->first]);
  }

  pimpl_->sent_disable_msg = false;

  auto param_callback =
    [this](std::vector<rclcpp::Parameter> parameters)
    {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = true;

      // Loop to assign changed parameters to the member variables
      for (const auto & parameter : parameters) {
        if (parameter.get_name() == "require_enable_button") {
          this->pimpl_->require_enable_button = parameter.get_value<rclcpp::PARAMETER_BOOL>();
        } else if (parameter.get_name() == "inverted_reverse") {
          this->pimpl_->inverted_reverse = parameter.get_value<rclcpp::PARAMETER_BOOL>();
        } else if (parameter.get_name() == "enable_button") {
          this->pimpl_->enable_button = parameter.get_value<rclcpp::PARAMETER_INTEGER>();
        } else if (parameter.get_name() == "enable_turbo_button") {
          this->pimpl_->enable_turbo_button = parameter.get_value<rclcpp::PARAMETER_INTEGER>();
        } else if (parameter.get_name() == "axis_linear.x") {
          this->pimpl_->axis_linear_map["x"] = parameter.get_value<rclcpp::PARAMETER_INTEGER>();
        } else if (parameter.get_name() == "axis_linear.y") {
          this->pimpl_->axis_linear_map["y"] = parameter.get_value<rclcpp::PARAMETER_INTEGER>();
        } else if (parameter.get_name() == "axis_linear.z") {
          this->pimpl_->axis_linear_map["z"] = parameter.get_value<rclcpp::PARAMETER_INTEGER>();
        } else if (parameter.get_name() == "axis_angular.yaw") {
          this->pimpl_->axis_angular_map["yaw"] = parameter.get_value<rclcpp::PARAMETER_INTEGER>();
        } else if (parameter.get_name() == "axis_angular.pitch") {
          this->pimpl_->axis_angular_map["pitch"] =
            parameter.get_value<rclcpp::PARAMETER_INTEGER>();
        } else if (parameter.get_name() == "axis_angular.roll") {
          this->pimpl_->axis_angular_map["roll"] = parameter.get_value<rclcpp::PARAMETER_INTEGER>();
        } else if (parameter.get_name() == "scale_linear_turbo.x") {
          this->pimpl_->scale_linear_map["turbo"]["x"] =
            parameter.get_value<rclcpp::PARAMETER_DOUBLE>();
        } else if (parameter.get_name() == "scale_linear_turbo.y") {
          this->pimpl_->scale_linear_map["turbo"]["y"] =
            parameter.get_value<rclcpp::PARAMETER_DOUBLE>();
        } else if (parameter.get_name() == "scale_linear_turbo.z") {
          this->pimpl_->scale_linear_map["turbo"]["z"] =
            parameter.get_value<rclcpp::PARAMETER_DOUBLE>();
        } else if (parameter.get_name() == "scale_linear.x") {
          this->pimpl_->scale_linear_map["normal"]["x"] =
            parameter.get_value<rclcpp::PARAMETER_DOUBLE>();
        } else if (parameter.get_name() == "scale_linear.y") {
          this->pimpl_->scale_linear_map["normal"]["y"] =
            parameter.get_value<rclcpp::PARAMETER_DOUBLE>();
        } else if (parameter.get_name() == "scale_linear.z") {
          this->pimpl_->scale_linear_map["normal"]["z"] =
            parameter.get_value<rclcpp::PARAMETER_DOUBLE>();
        } else if (parameter.get_name() == "scale_angular_turbo.yaw") {
          this->pimpl_->scale_angular_map["turbo"]["yaw"] =
            parameter.get_value<rclcpp::PARAMETER_DOUBLE>();
        } else if (parameter.get_name() == "scale_angular_turbo.pitch") {
          this->pimpl_->scale_angular_map["turbo"]["pitch"] =
            parameter.get_value<rclcpp::PARAMETER_DOUBLE>();
        } else if (parameter.get_name() == "scale_angular_turbo.roll") {
          this->pimpl_->scale_angular_map["turbo"]["roll"] =
            parameter.get_value<rclcpp::PARAMETER_DOUBLE>();
        } else if (parameter.get_name() == "scale_angular.yaw") {
          this->pimpl_->scale_angular_map["normal"]["yaw"] =
            parameter.get_value<rclcpp::PARAMETER_DOUBLE>();
        } else if (parameter.get_name() == "scale_angular.pitch") {
          this->pimpl_->scale_angular_map["normal"]["pitch"] =
            parameter.get_value<rclcpp::PARAMETER_DOUBLE>();
        } else if (parameter.get_name() == "scale_angular.roll") {
          this->pimpl_->scale_angular_map["normal"]["roll"] =
            parameter.get_value<rclcpp::PARAMETER_DOUBLE>();
        } else if (parameter.get_name() == "frame") {
          this->pimpl_->frame_id = parameter.get_value<rclcpp::PARAMETER_STRING>();
        }
      }
      return result;
    };

  callback_handle = this->add_on_set_parameters_callback(param_callback);
}

RosriderJoy::~RosriderJoy()
{
  delete pimpl_;
}

double getVal(
  const sensor_msgs::msg::Joy::SharedPtr joy_msg, const std::map<std::string, int64_t> & axis_map,
  const std::map<std::string, double> & scale_map, const std::string & fieldname)
{
  if (axis_map.find(fieldname) == axis_map.end() ||
    axis_map.at(fieldname) == -1L ||
    scale_map.find(fieldname) == scale_map.end() ||
    static_cast<int>(joy_msg->axes.size()) <= axis_map.at(fieldname))
  {
    return 0.0;
  }

  return joy_msg->axes[axis_map.at(fieldname)] * scale_map.at(fieldname);
}

bool buttonDown(const sensor_msgs::msg::Joy::SharedPtr joy_msg, int64_t button)
{
  return button >= 0 && static_cast<int64_t>(joy_msg->buttons.size()) > button &&
         joy_msg->buttons[button];
}

void RosriderJoy::Impl::sendCmdVelMsg(
  const sensor_msgs::msg::Joy::SharedPtr joy_msg,
  const std::string & which_map)
{
  if (publish_stamped_twist) {
    auto cmd_vel_stamped_msg = std::make_unique<geometry_msgs::msg::TwistStamped>();
    cmd_vel_stamped_msg->header.stamp = clock->now();
    cmd_vel_stamped_msg->header.frame_id = frame_id;
    fillCmdVelMsg(joy_msg, which_map, &cmd_vel_stamped_msg->twist);
    cmd_vel_stamped_pubs[active_robot]->publish(std::move(cmd_vel_stamped_msg));
  } else {
    auto cmd_vel_msg = std::make_unique<geometry_msgs::msg::Twist>();
    fillCmdVelMsg(joy_msg, which_map, cmd_vel_msg.get());
    cmd_vel_pubs[active_robot]->publish(std::move(cmd_vel_msg));
  }
  sent_disable_msg = false;
}

void RosriderJoy::Impl::sendStopMsg(size_t robot)
{
  // Initializes with zeros by default.
  if (publish_stamped_twist) {
    auto cmd_vel_stamped_msg = std::make_unique<geometry_msgs::msg::TwistStamped>();
    cmd_vel_stamped_msg->header.stamp = clock->now();
    cmd_vel_stamped_msg->header.frame_id = frame_id;
    cmd_vel_stamped_pubs[robot]->publish(std::move(cmd_vel_stamped_msg));
  } else {
    cmd_vel_pubs[robot]->publish(std::make_unique<geometry_msgs::msg::Twist>());
  }
}

bool RosriderJoy::Impl::sticksActive(const sensor_msgs::msg::Joy::SharedPtr joy_msg) const
{
  // joy_node zeroes axes inside its deadzone, so a centred stick reads exactly 0.
  for (const auto * axis_map : {&axis_linear_map, &axis_angular_map}) {
    for (const auto & axis : *axis_map) {
      if (axis.second >= 0 && static_cast<int64_t>(joy_msg->axes.size()) > axis.second &&
        std::fabs(joy_msg->axes[axis.second]) > 1e-3)
      {
        return true;
      }
    }
  }
  return false;
}

void RosriderJoy::Impl::sendRumble(double intensity)
{
  auto msg = std::make_unique<sensor_msgs::msg::JoyFeedback>();
  msg->type = sensor_msgs::msg::JoyFeedback::TYPE_RUMBLE;
  msg->id = 0;
  msg->intensity = static_cast<float>(intensity);
  rumble_pub->publish(std::move(msg));
  rumble_level = intensity;
  rumble_last_sent = std::chrono::steady_clock::now();
}

void RosriderJoy::Impl::playRumble(double intensity, int pulses, double on_sec, double off_sec)
{
  // A new pattern replaces the one playing; pulses == 0 just stops.
  rumble_steps.clear();
  intensity = std::clamp(intensity, 0.0, 1.0);
  on_sec = std::clamp(on_sec, 0.0, 5.0);
  off_sec = std::clamp(off_sec, 0.0, 5.0);
  pulses = std::clamp(pulses, 0, 10);
  for (int p = 0; p < pulses; ++p) {
    if (p > 0) {
      rumble_steps.emplace_back(0.0, off_sec);
    }
    rumble_steps.emplace_back(intensity, on_sec);
  }
  if (rumble_steps.empty() || intensity <= 0.0 || on_sec <= 0.0) {
    rumble_steps.clear();
    if (rumble_timer) {
      rumble_timer->cancel();
    }
    sendRumble(0.0);
    return;
  }
  sendRumble(rumble_steps.front().first);
  rumble_step_end = std::chrono::steady_clock::now() +
    std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(rumble_steps.front().second));
  if (!rumble_timer) {
    rumble_timer = node->create_wall_timer(
      std::chrono::milliseconds(20), [this]() {rumbleTick();});
  } else {
    rumble_timer->reset();
  }
}

void RosriderJoy::Impl::rumbleTick()
{
  const auto now = std::chrono::steady_clock::now();
  if (now < rumble_step_end) {
    // joy_node stops a buzz after 1 s, so keep a long one going.
    if (rumble_level > 0.0 && now - rumble_last_sent > std::chrono::milliseconds(900)) {
      sendRumble(rumble_level);
    }
    return;
  }
  rumble_steps.pop_front();
  if (rumble_steps.empty()) {
    sendRumble(0.0);
    rumble_timer->cancel();
    return;
  }
  sendRumble(rumble_steps.front().first);
  rumble_step_end = now + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(rumble_steps.front().second));
}

void RosriderJoy::Impl::handleUnlockCombo(const sensor_msgs::msg::Joy::SharedPtr joy_msg)
{
  if (unlock_buttons.empty()) {
    return;
  }
  const bool combo = std::all_of(
    unlock_buttons.begin(), unlock_buttons.end(),
    [&joy_msg](int64_t b) {return buttonDown(joy_msg, b);});
  if (combo && !unlock_combo_was_down) {
    unlocked = !unlocked;
    if (unlocked) {
      ROS_WARN_NAMED("RosriderJoy", "UNLOCKED: sticks drive without the enable button.");
      if (rumble_events) {
        playRumble(1.0, 1, 1.0, 0.0);  // one long, strong buzz
      }
    } else {
      ROS_INFO_NAMED("RosriderJoy", "Locked: hold the enable button to drive.");
      if (rumble_events) {
        playRumble(0.6, 1, 0.3, 0.0);  // one short buzz
      }
    }
  }
  unlock_combo_was_down = combo;
}

void RosriderJoy::Impl::handleSwitchButton(const sensor_msgs::msg::Joy::SharedPtr joy_msg)
{
  if (switch_robot_button < 0 || cmd_vel_topics.size() < 2) {
    return;
  }
  const bool down = buttonDown(joy_msg, switch_robot_button);
  if (down) {
    if (!switch_was_down) {
      switch_cancelled = false;
    }
    for (int64_t b : unlock_buttons) {
      if (b != switch_robot_button && buttonDown(joy_msg, b)) {
        switch_cancelled = true;
      }
    }
  } else if (switch_was_down && !switch_cancelled) {
    // Stop the robot we are leaving, then drive the next one.
    sendStopMsg(active_robot);
    active_robot = (active_robot + 1) % cmd_vel_topics.size();
    sent_disable_msg = false;
    ROS_INFO_NAMED(
      "RosriderJoy", "Driving %s (%zu of %zu).",
      cmd_vel_topics[active_robot].c_str(), active_robot + 1, cmd_vel_topics.size());
    if (rumble_events) {
      // One pulse per position in the list: 1 = first robot, 2 = second, ...
      playRumble(0.7, static_cast<int>(active_robot) + 1, 0.15, 0.15);
    }
  }
  switch_was_down = down;
}

void RosriderJoy::Impl::fillCmdVelMsg(
  const sensor_msgs::msg::Joy::SharedPtr joy_msg,
  const std::string & which_map,
  geometry_msgs::msg::Twist * cmd_vel_msg)
{
  double lin_x = getVal(joy_msg, axis_linear_map, scale_linear_map[which_map], "x");
  double ang_z = getVal(joy_msg, axis_angular_map, scale_angular_map[which_map], "yaw");

  cmd_vel_msg->linear.x = lin_x;
  cmd_vel_msg->linear.y = getVal(joy_msg, axis_linear_map, scale_linear_map[which_map], "y");
  cmd_vel_msg->linear.z = getVal(joy_msg, axis_linear_map, scale_linear_map[which_map], "z");
  cmd_vel_msg->angular.z = (lin_x < 0.0 && inverted_reverse) ? -ang_z : ang_z;
  cmd_vel_msg->angular.y = getVal(joy_msg, axis_angular_map, scale_angular_map[which_map], "pitch");
  cmd_vel_msg->angular.x = getVal(joy_msg, axis_angular_map, scale_angular_map[which_map], "roll");
}

void RosriderJoy::Impl::joyCallback(const sensor_msgs::msg::Joy::SharedPtr joy_msg)
{
  handleUnlockCombo(joy_msg);
  handleSwitchButton(joy_msg);

  if (buttonDown(joy_msg, enable_turbo_button)) {
    sendCmdVelMsg(joy_msg, "turbo");
  } else if (!require_enable_button || buttonDown(joy_msg, enable_button)) {
    sendCmdVelMsg(joy_msg, "normal");
  } else if (unlocked && sticksActive(joy_msg)) {
    // Unlocked: publish only while a stick is off centre, so an idle joystick does not
    // keep a twist_mux input busy with zeros.
    sendCmdVelMsg(joy_msg, "normal");
  } else {
    // When enable button is released (or the sticks are centred while unlocked),
    // immediately send a single no-motion command in order to stop the robot.
    if (!sent_disable_msg) {
      sendStopMsg(active_robot);
      sent_disable_msg = true;
    }
  }
}

}  // namespace rosrider_joy

RCLCPP_COMPONENTS_REGISTER_NODE(rosrider_joy::RosriderJoy)
