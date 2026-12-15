// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "pickplace_cycle/plugins/action/move_to.hpp"

namespace pickplace_cycle {

using pickplace_msgs::msg::ErrorCodes;

MoveTo::MoveTo(const std::string &name, const BT::NodeConfig &config)
    : RosActionNode<pickplace_msgs::action::MoveTo>(name, config, "move_to") {}

BT::PortsList MoveTo::providedPorts() {
  return {BT::InputPort<geometry_msgs::msg::Pose>(
              "pose", "Tool pose in the robot base frame (m)"),
          BT::InputPort<std::string>(
              "motion", "JOINT",
              "JOINT through free space, LINEAR straight near the table")};
}

void MoveTo::setGoal(Goal &goal) {
  auto pose = getInput<geometry_msgs::msg::Pose>("pose");
  if (!pose) {
    throw BT::RuntimeError(name(), ": missing pose: ", pose.error());
  }
  auto motion = getInput<std::string>("motion").value();
  if (motion == "JOINT") {
    goal.motion = Goal::JOINT;
  } else if (motion == "LINEAR") {
    goal.motion = Goal::LINEAR;
  } else {
    throw BT::RuntimeError(name(), ": motion must be JOINT or LINEAR, not ",
                           motion);
  }
  goal.target = pose.value();
}

BT::NodeStatus MoveTo::onResult(const WrappedResult &result) {
  if (!result.result) {
    return fail(*this, ErrorCodes::GOAL_REJECTED, "move_to gave no result");
  }
  if (result.code == rclcpp_action::ResultCode::SUCCEEDED &&
      result.result->error_code == ErrorCodes::NONE) {
    return BT::NodeStatus::SUCCESS;
  }
  return fail(*this, result.result->error_code, result.result->message);
}

} // namespace pickplace_cycle

BT_REGISTER_NODES(factory) {
  factory.registerNodeType<pickplace_cycle::MoveTo>("MoveTo");
}
