// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#ifndef PICKPLACE_CYCLE__PLUGINS__CONDITION__HOLDS_PART_HPP_
#define PICKPLACE_CYCLE__PLUGINS__CONDITION__HOLDS_PART_HPP_

#include <string>

#include "behaviortree_cpp/condition_node.h"

namespace pickplace_cycle {

/**
 * @brief Checks the gripper feedback: SUCCESS if a part is held
 */
class HoldsPart : public BT::ConditionNode {
public:
  /**
   * @brief A constructor for pickplace_cycle::HoldsPart
   * @param name Name of this step in the tree
   * @param config BT node configuration
   */
  HoldsPart(const std::string &name, const BT::NodeConfig &config);

  /**
   * @brief Creates list of BT ports
   * @return BT::PortsList Containing node-specific ports
   */
  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;
};

} // namespace pickplace_cycle

#endif // PICKPLACE_CYCLE__PLUGINS__CONDITION__HOLDS_PART_HPP_
