// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#ifndef PICKPLACE_CYCLE__BT_ERROR_HPP_
#define PICKPLACE_CYCLE__BT_ERROR_HPP_

#include <cstdint>
#include <string>

#include "behaviortree_cpp/tree_node.h"
#include "rclcpp/rclcpp.hpp"

namespace pickplace_cycle {

/**
 * @brief Leave the error of a failed step on the blackboard ("error_code",
 * "error_message"), for a fallback to react to and for the result of the cycle
 * @param node The tree node that failed
 * @param code One of pickplace_msgs/ErrorCodes
 * @param message What went wrong
 * @param with_step Put the name of the step in front of the message
 * @return BT::NodeStatus::FAILURE
 */
inline BT::NodeStatus setError(const BT::TreeNode &node, uint16_t code,
                               const std::string &message,
                               bool with_step = true) {
  const auto &blackboard = node.config().blackboard;
  blackboard->set<uint16_t>("error_code", code);
  blackboard->set<std::string>(
      "error_message", with_step ? node.name() + ": " + message : message);
  return BT::NodeStatus::FAILURE;
}

/**
 * @brief Report a failed step: log it as an error and leave it on the
 * blackboard, see setError()
 * @param node The tree node that failed
 * @param code One of pickplace_msgs/ErrorCodes
 * @param message What went wrong
 * @return BT::NodeStatus::FAILURE
 */
inline BT::NodeStatus fail(const BT::TreeNode &node, uint16_t code,
                           const std::string &message) {
  auto ros_node =
      node.config().blackboard->get<rclcpp::Node::SharedPtr>("node");
  RCLCPP_ERROR(ros_node->get_logger(), "%s: %s (error %u)", node.name().c_str(),
               message.c_str(), code);
  return setError(node, code, message);
}

} // namespace pickplace_cycle

#endif // PICKPLACE_CYCLE__BT_ERROR_HPP_
