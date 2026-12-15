// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "pickplace_cycle/plugins/action/gripper.hpp"

namespace pickplace_cycle {

using pickplace_msgs::msg::ErrorCodes;

Gripper::Gripper(const std::string &name, const BT::NodeConfig &config)
    : RosServiceNode<pickplace_msgs::srv::Gripper>(name, config, "gripper") {}

BT::PortsList Gripper::providedPorts() {
  return {BT::InputPort<bool>("close", "true: close, false: open"),
          BT::OutputPort<bool>("holds_part", "{holds_part}",
                               "Gripper feedback: a part is held")};
}

void Gripper::setRequest(Request &request) {
  auto close = getInput<bool>("close");
  if (!close) {
    throw BT::RuntimeError(name(), ": missing close: ", close.error());
  }
  request.close = close.value();
}

BT::NodeStatus Gripper::onResponse(const Response &response) {
  if (response.error_code != ErrorCodes::NONE) {
    return fail(*this, response.error_code, response.message);
  }
  setOutput("holds_part", response.holds_part);
  return BT::NodeStatus::SUCCESS;
}

} // namespace pickplace_cycle

BT_REGISTER_NODES(factory) {
  factory.registerNodeType<pickplace_cycle::Gripper>("Gripper");
}
