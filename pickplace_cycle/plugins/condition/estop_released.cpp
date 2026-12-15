// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "pickplace_cycle/bt_error.hpp"
#include "pickplace_cycle/plugins/condition/estop_released.hpp"
#include "pickplace_msgs/msg/error_codes.hpp"

namespace pickplace_cycle {

using pickplace_msgs::msg::ErrorCodes;
using pickplace_msgs::msg::RobotState;

EStopReleased::EStopReleased(const std::string &name,
                             const BT::NodeConfig &config)
    : BT::ConditionNode(name, config) {
  node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
  callback_group_ = node_->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, false);
  executor_.add_callback_group(callback_group_,
                               node_->get_node_base_interface());
  rclcpp::SubscriptionOptions options;
  options.callback_group = callback_group_;
  // only the latest state counts: older ones would still show an E-stop
  // that was released while the cycle was idle
  subscription_ = node_->create_subscription<RobotState>(
      "robot_state", 1, [this](const RobotState &msg) { state_ = msg; },
      options);
}

BT::NodeStatus EStopReleased::tick() {
  executor_.spin_some();
  // a condition must answer at once: on the very first tick, give the
  // robot's state up to 1 s to arrive
  for (int i = 0; !state_ && i < 20; ++i) {
    executor_.spin_once(std::chrono::milliseconds(50));
  }
  if (!state_) {
    return fail(*this, ErrorCodes::SERVER_UNAVAILABLE,
                "no robot_state from the robot");
  }
  // a stop is only reported on a fresh state: the latest one may be from just
  // before a release or a reset, e.g. when a run is started right after it
  if (state_->estop_active || state_->reset_required) {
    const auto stamp = state_->header.stamp;
    for (int i = 0; i < 4 && state_->header.stamp == stamp; ++i) {
      executor_.spin_once(std::chrono::milliseconds(50));
    }
  }
  // the robot has stopped by itself, the cycle reacts: abort and wait
  if (state_->estop_active) {
    RCLCPP_ERROR(node_->get_logger(), "Emergency stop pressed, cycle aborted");
    return setError(*this, ErrorCodes::EMERGENCY_STOP,
                    "Emergency stop pressed, cycle aborted", false);
  }
  if (state_->reset_required) {
    RCLCPP_ERROR(node_->get_logger(),
                 "Reset required after the emergency stop, call /reset");
    return setError(*this, ErrorCodes::RESET_REQUIRED,
                    "Reset required after the emergency stop, call /reset",
                    false);
  }
  return BT::NodeStatus::SUCCESS;
}

} // namespace pickplace_cycle

BT_REGISTER_NODES(factory) {
  factory.registerNodeType<pickplace_cycle::EStopReleased>("EStopReleased");
}
