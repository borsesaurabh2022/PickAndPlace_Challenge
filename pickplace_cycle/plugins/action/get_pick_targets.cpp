// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#include <deque>
#include <memory>
#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/decorators/loop_node.h"
#include "pickplace_cycle/plugins/action/get_pick_targets.hpp"

namespace pickplace_cycle {

using pickplace_msgs::msg::ErrorCodes;
using pickplace_msgs::msg::PickTarget;

GetPickTargets::GetPickTargets(const std::string &name,
                               const BT::NodeConfig &config)
    : RosServiceNode<pickplace_msgs::srv::GetPickTargets>(name, config,
                                                          "get_pick_targets") {}

BT::PortsList GetPickTargets::providedPorts() {
  return {BT::InputPort<std::string>("method", "threshold",
                                     "Detection method: threshold or edges"),
          BT::OutputPort<BT::SharedQueue<PickTarget>>(
              "targets", "All parts, in the order they are handled")};
}

void GetPickTargets::setRequest(Request &request) {
  request.method = getInput<std::string>("method").value();
}

BT::NodeStatus GetPickTargets::onResponse(const Response &response) {
  if (response.error_code != ErrorCodes::NONE) {
    return fail(*this, response.error_code, response.message);
  }
  auto targets = std::make_shared<std::deque<PickTarget>>(
      response.targets.begin(), response.targets.end());
  setOutput("targets", targets);
  RCLCPP_INFO(node_->get_logger(), "%s: %s", name().c_str(),
              response.message.c_str());
  return BT::NodeStatus::SUCCESS;
}

} // namespace pickplace_cycle

BT_REGISTER_NODES(factory) {
  factory.registerNodeType<pickplace_cycle::GetPickTargets>("GetPickTargets");
  // runs its child once per target: the pick and place of one part
  factory.registerNodeType<BT::LoopNode<pickplace_msgs::msg::PickTarget>>(
      "LoopPickTargets");
}
