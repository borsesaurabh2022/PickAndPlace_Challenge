// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#include <cstdint>
#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "pickplace_cycle/plugins/condition/last_error_is.hpp"

namespace pickplace_cycle {

LastErrorIs::LastErrorIs(const std::string &name, const BT::NodeConfig &config)
    : BT::ConditionNode(name, config) {}

BT::PortsList LastErrorIs::providedPorts() {
  return {BT::InputPort<uint16_t>(
      "code", "One of pickplace_msgs/ErrorCodes, e.g. 502 GRIP_FAILED")};
}

BT::NodeStatus LastErrorIs::tick() {
  auto code = getInput<uint16_t>("code");
  if (!code) {
    throw BT::RuntimeError(name(), ": missing code: ", code.error());
  }
  const auto last_error = config().blackboard->get<uint16_t>("error_code");
  return last_error == code.value() ? BT::NodeStatus::SUCCESS
                                    : BT::NodeStatus::FAILURE;
}

} // namespace pickplace_cycle

BT_REGISTER_NODES(factory) {
  factory.registerNodeType<pickplace_cycle::LastErrorIs>("LastErrorIs");
}
