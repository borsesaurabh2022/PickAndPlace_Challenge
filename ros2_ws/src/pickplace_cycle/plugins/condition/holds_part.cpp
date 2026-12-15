// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "pickplace_cycle/bt_error.hpp"
#include "pickplace_cycle/plugins/condition/holds_part.hpp"
#include "pickplace_msgs/msg/error_codes.hpp"

namespace pickplace_cycle {

HoldsPart::HoldsPart(const std::string &name, const BT::NodeConfig &config)
    : BT::ConditionNode(name, config) {}

BT::PortsList HoldsPart::providedPorts() {
  return {BT::InputPort<bool>("holds_part", "Gripper feedback after closing")};
}

BT::NodeStatus HoldsPart::tick() {
  auto holds_part = getInput<bool>("holds_part");
  if (!holds_part) {
    throw BT::RuntimeError(name(),
                           ": missing holds_part: ", holds_part.error());
  }
  if (holds_part.value()) {
    return BT::NodeStatus::SUCCESS;
  }
  return fail(*this, pickplace_msgs::msg::ErrorCodes::GRIP_FAILED,
              "No part between the fingers after closing the gripper");
}

} // namespace pickplace_cycle

BT_REGISTER_NODES(factory) {
  factory.registerNodeType<pickplace_cycle::HoldsPart>("HoldsPart");
}
