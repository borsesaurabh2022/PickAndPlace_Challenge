// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#ifndef PICKPLACE_CYCLE__PLUGINS__ACTION__TARGET_POSES_HPP_
#define PICKPLACE_CYCLE__PLUGINS__ACTION__TARGET_POSES_HPP_

#include <string>

#include "behaviortree_cpp/action_node.h"

namespace pickplace_cycle {

/**
 * @brief Splits one pick target into the part id and its approach and pick
 * poses, which the tree cannot reach inside the message itself
 */
class TargetPoses : public BT::SyncActionNode {
public:
  /**
   * @brief A constructor for pickplace_cycle::TargetPoses
   * @param name Name of this step in the tree
   * @param config BT node configuration
   */
  TargetPoses(const std::string &name, const BT::NodeConfig &config);

  /**
   * @brief Creates list of BT ports
   * @return BT::PortsList Containing node-specific ports
   */
  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;
};

} // namespace pickplace_cycle

#endif // PICKPLACE_CYCLE__PLUGINS__ACTION__TARGET_POSES_HPP_
