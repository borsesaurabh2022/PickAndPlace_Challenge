// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#ifndef PICKPLACE_CYCLE__PLUGINS__CONDITION__ESTOP_RELEASED_HPP_
#define PICKPLACE_CYCLE__PLUGINS__CONDITION__ESTOP_RELEASED_HPP_

#include <optional>
#include <string>

#include "behaviortree_cpp/condition_node.h"
#include "pickplace_msgs/msg/robot_state.hpp"
#include "rclcpp/rclcpp.hpp"

namespace pickplace_cycle {

/**
 * @brief Guards the cycle: SUCCESS while the emergency stop is released and
 * the robot is reset, from the robot's robot_state
 */
class EStopReleased : public BT::ConditionNode {
public:
  /**
   * @brief A constructor for pickplace_cycle::EStopReleased
   * @param name Name of this step in the tree
   * @param config BT node configuration
   */
  EStopReleased(const std::string &name, const BT::NodeConfig &config);

  /**
   * @brief Creates list of BT ports
   * @return BT::PortsList Empty, the state comes from the robot
   */
  static BT::PortsList providedPorts() { return {}; }

  BT::NodeStatus tick() override;

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<pickplace_msgs::msg::RobotState>::SharedPtr
      subscription_;
  std::optional<pickplace_msgs::msg::RobotState> state_;
};

} // namespace pickplace_cycle

#endif // PICKPLACE_CYCLE__PLUGINS__CONDITION__ESTOP_RELEASED_HPP_
