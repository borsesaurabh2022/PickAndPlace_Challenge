// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#ifndef PICKPLACE_CYCLE__PLUGINS__ACTION__GET_PICK_TARGETS_HPP_
#define PICKPLACE_CYCLE__PLUGINS__ACTION__GET_PICK_TARGETS_HPP_

#include <string>

#include "pickplace_cycle/ros_service_node.hpp"
#include "pickplace_msgs/msg/pick_target.hpp"
#include "pickplace_msgs/srv/get_pick_targets.hpp"

namespace pickplace_cycle {

/**
 * @brief Asks calibration for all detected parts as 6D pick targets
 */
class GetPickTargets
    : public RosServiceNode<pickplace_msgs::srv::GetPickTargets> {
public:
  /**
   * @brief A constructor for pickplace_cycle::GetPickTargets
   * @param name Name of this step in the tree
   * @param config BT node configuration
   */
  GetPickTargets(const std::string &name, const BT::NodeConfig &config);

  /**
   * @brief Creates list of BT ports
   * @return BT::PortsList Containing node-specific ports
   */
  static BT::PortsList providedPorts();

protected:
  /**
   * @brief Fill the request with the detection method
   */
  void setRequest(Request &request) override;

  /**
   * @brief SUCCESS with the targets as a queue, FAILURE with the error
   */
  BT::NodeStatus onResponse(const Response &response) override;
};

} // namespace pickplace_cycle

#endif // PICKPLACE_CYCLE__PLUGINS__ACTION__GET_PICK_TARGETS_HPP_
