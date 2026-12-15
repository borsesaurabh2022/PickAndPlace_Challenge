// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#ifndef PICKPLACE_CYCLE__BT_ERROR_HPP_
#define PICKPLACE_CYCLE__BT_ERROR_HPP_

#include <cstdint>
#include <string>

#include "behaviortree_cpp/tree_node.h"
#include "rclcpp/rclcpp.hpp"

namespace pickplace_cycle {

/**
 * @brief Report a failed step: log it and leave it on the blackboard
 * ("error_code", "error_message") for the result of the cycle
 * @param node The tree node that failed
 * @param code One of pickplace_msgs/ErrorCodes
 * @param message What went wrong
 * @return BT::NodeStatus::FAILURE
 */
inline BT::NodeStatus fail(const BT::TreeNode &node, uint16_t code,
                           const std::string &message) {
  const auto &blackboard = node.config().blackboard;
  auto ros_node = blackboard->get<rclcpp::Node::SharedPtr>("node");
  RCLCPP_ERROR(ros_node->get_logger(), "%s: %s (error %u)", node.name().c_str(),
               message.c_str(), code);
  blackboard->set<uint16_t>("error_code", code);
  blackboard->set<std::string>("error_message", node.name() + ": " + message);
  return BT::NodeStatus::FAILURE;
}

} // namespace pickplace_cycle

#endif // PICKPLACE_CYCLE__BT_ERROR_HPP_
