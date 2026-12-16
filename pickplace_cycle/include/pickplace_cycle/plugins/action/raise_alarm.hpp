// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#ifndef PICKPLACE_CYCLE__PLUGINS__ACTION__RAISE_ALARM_HPP_
#define PICKPLACE_CYCLE__PLUGINS__ACTION__RAISE_ALARM_HPP_

#include <string>

#include "behaviortree_cpp/action_node.h"
#include "pickplace_msgs/msg/alarm.hpp"
#include "rclcpp/rclcpp.hpp"

namespace pickplace_cycle {

/**
 * @brief Raises an alarm for the operator on the topic "alarm", for the part
 * being handled
 */
class RaiseAlarm : public BT::SyncActionNode {
public:
  /**
   * @brief A constructor for pickplace_cycle::RaiseAlarm
   * @param name Name of this step in the tree
   * @param config BT node configuration
   */
  RaiseAlarm(const std::string &name, const BT::NodeConfig &config);

  /**
   * @brief Creates list of BT ports
   * @return BT::PortsList Containing node-specific ports
   */
  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<pickplace_msgs::msg::Alarm>::SharedPtr publisher_;
};

} // namespace pickplace_cycle

#endif // PICKPLACE_CYCLE__PLUGINS__ACTION__RAISE_ALARM_HPP_
