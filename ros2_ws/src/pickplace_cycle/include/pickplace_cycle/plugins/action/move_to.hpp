// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#ifndef PICKPLACE_CYCLE__PLUGINS__ACTION__MOVE_TO_HPP_
#define PICKPLACE_CYCLE__PLUGINS__ACTION__MOVE_TO_HPP_

#include <string>

#include "geometry_msgs/msg/pose.hpp"
#include "pickplace_cycle/ros_action_node.hpp"
#include "pickplace_msgs/action/move_to.hpp"

namespace pickplace_cycle {

/**
 * @brief Moves the tool to a pose, through the robot's move_to action
 */
class MoveTo : public RosActionNode<pickplace_msgs::action::MoveTo> {
public:
  /**
   * @brief A constructor for pickplace_cycle::MoveTo
   * @param name Name of this step in the tree
   * @param config BT node configuration
   */
  MoveTo(const std::string &name, const BT::NodeConfig &config);

  /**
   * @brief Creates list of BT ports
   * @return BT::PortsList Containing node-specific ports
   */
  static BT::PortsList providedPorts();

protected:
  /**
   * @brief Fill the goal with the pose and the motion type
   */
  void setGoal(Goal &goal) override;

  /**
   * @brief SUCCESS when the robot arrived, FAILURE with its error otherwise
   */
  BT::NodeStatus onResult(const WrappedResult &result) override;
};

} // namespace pickplace_cycle

#endif // PICKPLACE_CYCLE__PLUGINS__ACTION__MOVE_TO_HPP_
