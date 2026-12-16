// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#ifndef PICKPLACE_CYCLE__CYCLE_NODE_HPP_
#define PICKPLACE_CYCLE__CYCLE_NODE_HPP_

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/loggers/abstract_logger.h"
#include "geometry_msgs/msg/pose.hpp"
#include "pickplace_msgs/action/run_cycle.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace pickplace_cycle {

/**
 * @brief Logs every step of the tree as it starts, and keeps track of the
 * running step and of the parts placed for the feedback and the result
 */
class StepLogger : public BT::StatusChangeLogger {
public:
  /**
   * @brief A constructor for pickplace_cycle::StepLogger
   * @param root Root node of the tree to follow
   * @param blackboard Blackboard of the tree, for the id of the current part
   * @param logger Where the steps are logged
   */
  StepLogger(BT::TreeNode *root, BT::Blackboard::Ptr blackboard,
             const rclcpp::Logger &logger);

  void callback(BT::Duration timestamp, const BT::TreeNode &node,
                BT::NodeStatus prev_status, BT::NodeStatus status) override;
  void flush() override {}

  /**
   * @brief Forget the step and the parts of the last run
   */
  void reset();

  std::string step();
  unsigned parts_placed();
  std::vector<int> skipped_parts();

private:
  BT::Blackboard::Ptr blackboard_;
  rclcpp::Logger logger_;
  std::mutex mutex_;
  std::string step_;
  unsigned parts_placed_ = 0;
  std::vector<int> skipped_parts_;
};

/**
 * @brief Runs the pick and place behavior tree on request of the run_cycle
 * action
 */
class CycleNode : public rclcpp::Node {
public:
  using RunCycle = pickplace_msgs::action::RunCycle;
  using GoalHandle = rclcpp_action::ServerGoalHandle<RunCycle>;

  /**
   * @brief A constructor for pickplace_cycle::CycleNode, reads the parameters
   */
  CycleNode();

  /**
   * @brief Load the plugins and the tree, and offer run_cycle. Separate from
   * the constructor because the tree needs shared_from_this()
   */
  void init();

  /**
   * @brief Wait for a running cycle to stop, then release the tree and the
   * blackboard. They hold this node, which could otherwise not be destroyed
   */
  void close();

private:
  rclcpp_action::GoalResponse
  handleGoal(const rclcpp_action::GoalUUID &uuid,
             std::shared_ptr<const RunCycle::Goal> goal);
  rclcpp_action::CancelResponse
  handleCancel(const std::shared_ptr<GoalHandle> goal_handle);
  void handleAccepted(const std::shared_ptr<GoalHandle> goal_handle);

  /**
   * @brief Tick the tree until the cycle has finished, in its own thread
   */
  void execute(const std::shared_ptr<GoalHandle> goal_handle);

  /**
   * @brief Put the parts placed and skipped so far into the result
   */
  void fillCounts(RunCycle::Result &result);

  /**
   * @brief Summary for the result and the log, e.g. "3 parts placed, 1
   * skipped: part 2 (not gripped)"
   */
  static std::string summary(const RunCycle::Result &result);

  std::string tree_file_;
  std::vector<std::string> plugins_;
  geometry_msgs::msg::Pose home_;
  geometry_msgs::msg::Pose place_;
  geometry_msgs::msg::Pose place_above_;
  double part_timeout_s_;
  double tick_rate_;

  BT::BehaviorTreeFactory factory_;
  BT::Blackboard::Ptr blackboard_;
  BT::Tree tree_;
  std::unique_ptr<StepLogger> step_logger_;
  rclcpp_action::Server<RunCycle>::SharedPtr server_;
  std::atomic<bool> running_{false};
};

} // namespace pickplace_cycle

#endif // PICKPLACE_CYCLE__CYCLE_NODE_HPP_
