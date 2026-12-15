// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#ifndef PICKPLACE_CYCLE__PLUGINS__ACTION__GRIPPER_HPP_
#define PICKPLACE_CYCLE__PLUGINS__ACTION__GRIPPER_HPP_

#include <string>

#include "pickplace_cycle/ros_service_node.hpp"
#include "pickplace_msgs/srv/gripper.hpp"

namespace pickplace_cycle {

/**
 * @brief Opens or closes the gripper, through the robot's gripper service
 */
class Gripper : public RosServiceNode<pickplace_msgs::srv::Gripper> {
public:
  /**
   * @brief A constructor for pickplace_cycle::Gripper
   * @param name Name of this step in the tree
   * @param config BT node configuration
   */
  Gripper(const std::string &name, const BT::NodeConfig &config);

  /**
   * @brief Creates list of BT ports
   * @return BT::PortsList Containing node-specific ports
   */
  static BT::PortsList providedPorts();

protected:
  /**
   * @brief Fill the request: close or open
   */
  void setRequest(Request &request) override;

  /**
   * @brief SUCCESS and the gripper feedback, FAILURE with the robot's error
   */
  BT::NodeStatus onResponse(const Response &response) override;
};

} // namespace pickplace_cycle

#endif // PICKPLACE_CYCLE__PLUGINS__ACTION__GRIPPER_HPP_
