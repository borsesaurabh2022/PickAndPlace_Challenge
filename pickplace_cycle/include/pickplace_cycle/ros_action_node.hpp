// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#ifndef PICKPLACE_CYCLE__ROS_ACTION_NODE_HPP_
#define PICKPLACE_CYCLE__ROS_ACTION_NODE_HPP_

#include <chrono>
#include <future>
#include <memory>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "pickplace_cycle/bt_error.hpp"
#include "pickplace_msgs/msg/error_codes.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace pickplace_cycle {

/**
 * @brief Base class for a tree step that runs a ROS action
 *
 * The goal is sent when the step starts, the step stays RUNNING until the
 * result arrives, and the goal is cancelled when the tree halts the step. The
 * ROS node comes from the blackboard entry "node"; the client has its own
 * callback group, spun while the step runs, so the tree never blocks.
 */
template <class ActionT> class RosActionNode : public BT::StatefulActionNode {
public:
  using Goal = typename ActionT::Goal;
  using GoalHandle = rclcpp_action::ClientGoalHandle<ActionT>;
  using WrappedResult = typename GoalHandle::WrappedResult;

  /**
   * @brief A constructor for pickplace_cycle::RosActionNode
   * @param name Name of this step in the tree
   * @param config BT node configuration
   * @param action_name Action this step creates a client for
   */
  RosActionNode(const std::string &name, const BT::NodeConfig &config,
                const std::string &action_name)
      : BT::StatefulActionNode(name, config), action_name_(action_name) {
    node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
    callback_group_ = node_->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive, false);
    executor_.add_callback_group(callback_group_,
                                 node_->get_node_base_interface());
    client_ = rclcpp_action::create_client<ActionT>(node_, action_name,
                                                    callback_group_);
  }

protected:
  /**
   * @brief Fill the goal from the input ports
   * @param goal The goal to send
   */
  virtual void setGoal(Goal &goal) = 0;

  /**
   * @brief Turn the finished action into SUCCESS or FAILURE
   * @param result Status and result of the action
   */
  virtual BT::NodeStatus onResult(const WrappedResult &result) = 0;

  BT::NodeStatus onStart() override {
    if (!client_->wait_for_action_server(std::chrono::seconds(1))) {
      return fail(*this, pickplace_msgs::msg::ErrorCodes::SERVER_UNAVAILABLE,
                  action_name_ + " is not available");
    }
    Goal goal;
    setGoal(goal);
    goal_handle_.reset();
    goal_handle_future_ = client_->async_send_goal(goal);
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override {
    executor_.spin_some();
    if (!goal_handle_) {
      if (!isReady(goal_handle_future_)) {
        return BT::NodeStatus::RUNNING;
      }
      goal_handle_ = goal_handle_future_.get();
      if (!goal_handle_) {
        return fail(*this, pickplace_msgs::msg::ErrorCodes::GOAL_REJECTED,
                    action_name_ + " rejected the goal");
      }
      result_future_ = client_->async_get_result(goal_handle_);
    }
    if (!isReady(result_future_)) {
      return BT::NodeStatus::RUNNING;
    }
    goal_handle_.reset();
    return onResult(result_future_.get());
  }

  void onHalted() override {
    // the tree stopped this step, so the action must stop too
    if (goal_handle_) {
      client_->async_cancel_goal(goal_handle_);
      executor_.spin_some();
      goal_handle_.reset();
    }
  }

  rclcpp::Node::SharedPtr node_;
  std::string action_name_;

private:
  template <class FutureT> static bool isReady(const FutureT &future) {
    return future.wait_for(std::chrono::seconds(0)) ==
           std::future_status::ready;
  }

  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  typename rclcpp_action::Client<ActionT>::SharedPtr client_;
  std::shared_future<typename GoalHandle::SharedPtr> goal_handle_future_;
  std::shared_future<WrappedResult> result_future_;
  typename GoalHandle::SharedPtr goal_handle_;
};

} // namespace pickplace_cycle

#endif // PICKPLACE_CYCLE__ROS_ACTION_NODE_HPP_
