// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "geometry_msgs/msg/pose.hpp"
#include "pickplace_cycle/plugins/action/target_poses.hpp"
#include "pickplace_msgs/msg/pick_target.hpp"
#include "rclcpp/rclcpp.hpp"

namespace pickplace_cycle {

using geometry_msgs::msg::Pose;
using pickplace_msgs::msg::PickTarget;

TargetPoses::TargetPoses(const std::string &name, const BT::NodeConfig &config)
    : BT::SyncActionNode(name, config) {}

BT::PortsList TargetPoses::providedPorts() {
  return {BT::InputPort<PickTarget>("target", "The part to handle now"),
          BT::OutputPort<int>("part_id", "Id of the part"),
          BT::OutputPort<Pose>("approach", "Straight above the part"),
          BT::OutputPort<Pose>("pick", "Where the gripper closes")};
}

BT::NodeStatus TargetPoses::tick() {
  auto target = getInput<PickTarget>("target");
  if (!target) {
    throw BT::RuntimeError(name(), ": missing target: ", target.error());
  }
  const auto &pick = target->pick.position;
  auto node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
  RCLCPP_INFO(node->get_logger(), "Part %d: pick at (%.0f, %.0f, %.0f) mm",
              target->detection.part_id, pick.x * 1000, pick.y * 1000,
              pick.z * 1000);
  setOutput("part_id", static_cast<int>(target->detection.part_id));
  setOutput("approach", target->approach);
  setOutput("pick", target->pick);
  return BT::NodeStatus::SUCCESS;
}

} // namespace pickplace_cycle

BT_REGISTER_NODES(factory) {
  factory.registerNodeType<pickplace_cycle::TargetPoses>("TargetPoses");
}
