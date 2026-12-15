// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#ifndef PICKPLACE_CYCLE__PLUGINS__ACTION__WAIT_FOR_PART_HPP_
#define PICKPLACE_CYCLE__PLUGINS__ACTION__WAIT_FOR_PART_HPP_

#include <chrono>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

namespace pickplace_cycle {

/**
 * @brief Waits until the robot's part_present input is true, with a timeout
 */
class WaitForPart : public BT::StatefulActionNode {
public:
  /**
   * @brief A constructor for pickplace_cycle::WaitForPart
   * @param name Name of this step in the tree
   * @param config BT node configuration
   */
  WaitForPart(const std::string &name, const BT::NodeConfig &config);

  /**
   * @brief Creates list of BT ports
   * @return BT::PortsList Containing node-specific ports
   */
  static BT::PortsList providedPorts();

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  /**
   * @brief SUCCESS once a part is present, FAILURE after the timeout
   */
  BT::NodeStatus check();

  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr subscription_;
  bool part_present_ = false;
  double timeout_s_ = 0.0;
  std::chrono::steady_clock::time_point deadline_;
};

} // namespace pickplace_cycle

#endif // PICKPLACE_CYCLE__PLUGINS__ACTION__WAIT_FOR_PART_HPP_
