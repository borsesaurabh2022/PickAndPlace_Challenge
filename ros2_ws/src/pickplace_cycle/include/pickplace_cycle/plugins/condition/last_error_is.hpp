// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#ifndef PICKPLACE_CYCLE__PLUGINS__CONDITION__LAST_ERROR_IS_HPP_
#define PICKPLACE_CYCLE__PLUGINS__CONDITION__LAST_ERROR_IS_HPP_

#include <string>

#include "behaviortree_cpp/condition_node.h"

namespace pickplace_cycle {

/**
 * @brief Checks why the last step failed: SUCCESS if the error code it left
 * on the blackboard is the given one, so a fallback can react to that error
 * only
 */
class LastErrorIs : public BT::ConditionNode {
public:
  /**
   * @brief A constructor for pickplace_cycle::LastErrorIs
   * @param name Name of this step in the tree
   * @param config BT node configuration
   */
  LastErrorIs(const std::string &name, const BT::NodeConfig &config);

  /**
   * @brief Creates list of BT ports
   * @return BT::PortsList Containing node-specific ports
   */
  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;
};

} // namespace pickplace_cycle

#endif // PICKPLACE_CYCLE__PLUGINS__CONDITION__LAST_ERROR_IS_HPP_
