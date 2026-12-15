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
  return {BT::InputPort<bool>("holds_part", "Gripper feedback after closing"),
          BT::InputPort<int>("attempt", 1, "Number of this grip attempt")};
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
  const int part_id = config().blackboard->get<int>("part_id");
  const int attempt = getInput<int>("attempt").value();
  auto node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
  RCLCPP_ERROR(node->get_logger(),
               "Part %d: no part in the gripper after closing (attempt %d)",
               part_id, attempt);
  return setError(*this, pickplace_msgs::msg::ErrorCodes::GRIP_FAILED,
                  "no part in the gripper after closing");
}

} // namespace pickplace_cycle

BT_REGISTER_NODES(factory) {
  factory.registerNodeType<pickplace_cycle::HoldsPart>("HoldsPart");
}
