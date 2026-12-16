// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#include <cstdio>
#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "pickplace_cycle/bt_error.hpp"
#include "pickplace_cycle/plugins/action/wait_for_part.hpp"
#include "pickplace_msgs/msg/error_codes.hpp"

namespace pickplace_cycle {

WaitForPart::WaitForPart(const std::string &name, const BT::NodeConfig &config)
    : BT::StatefulActionNode(name, config) {
  node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
  callback_group_ = node_->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, false);
  executor_.add_callback_group(callback_group_,
                               node_->get_node_base_interface());
  rclcpp::SubscriptionOptions options;
  options.callback_group = callback_group_;
  // the robot publishes the input latched, so its last value arrives at once
  subscription_ = node_->create_subscription<std_msgs::msg::Bool>(
      "part_present", rclcpp::QoS(1).reliable().transient_local(),
      [this](const std_msgs::msg::Bool &msg) { part_present_ = msg.data; },
      options);
}

BT::PortsList WaitForPart::providedPorts() {
  return {BT::InputPort<double>("timeout", 3.0, "Longest wait, in s")};
}

BT::NodeStatus WaitForPart::onStart() {
  timeout_s_ = getInput<double>("timeout").value();
  deadline_ = std::chrono::steady_clock::now() +
              std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                  std::chrono::duration<double>(timeout_s_));
  return check();
}

BT::NodeStatus WaitForPart::onRunning() { return check(); }

void WaitForPart::onHalted() {}

BT::NodeStatus WaitForPart::check() {
  executor_.spin_some();
  if (part_present_) {
    return BT::NodeStatus::SUCCESS;
  }
  if (std::chrono::steady_clock::now() >= deadline_) {
    char message[64];
    std::snprintf(message, sizeof(message), "No part within %.1f s",
                  timeout_s_);
    return fail(*this, pickplace_msgs::msg::ErrorCodes::PART_TIMEOUT, message);
  }
  return BT::NodeStatus::RUNNING;
}

} // namespace pickplace_cycle

BT_REGISTER_NODES(factory) {
  factory.registerNodeType<pickplace_cycle::WaitForPart>("WaitForPart");
}
