// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#ifndef PICKPLACE_CYCLE__ROS_SERVICE_NODE_HPP_
#define PICKPLACE_CYCLE__ROS_SERVICE_NODE_HPP_

#include <chrono>
#include <future>
#include <memory>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "pickplace_cycle/bt_error.hpp"
#include "pickplace_msgs/msg/error_codes.hpp"
#include "rclcpp/rclcpp.hpp"

namespace pickplace_cycle {

/**
 * @brief Base class for a tree step that calls a ROS service
 *
 * The request is sent when the step starts and the step stays RUNNING until
 * the response arrives. The ROS node comes from the blackboard entry "node";
 * the client has its own callback group, spun while the step runs, so the
 * tree never blocks.
 */
template <class ServiceT> class RosServiceNode : public BT::StatefulActionNode {
public:
  using Request = typename ServiceT::Request;
  using Response = typename ServiceT::Response;

  /**
   * @brief A constructor for pickplace_cycle::RosServiceNode
   * @param name Name of this step in the tree
   * @param config BT node configuration
   * @param service_name Service this step creates a client for
   */
  RosServiceNode(const std::string &name, const BT::NodeConfig &config,
                 const std::string &service_name)
      : BT::StatefulActionNode(name, config), service_name_(service_name) {
    node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
    callback_group_ = node_->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive, false);
    executor_.add_callback_group(callback_group_,
                                 node_->get_node_base_interface());
    client_ = node_->create_client<ServiceT>(
        service_name, rclcpp::ServicesQoS(), callback_group_);
  }

protected:
  /**
   * @brief Fill the request from the input ports
   * @param request The request to send
   */
  virtual void setRequest(Request &request) = 0;

  /**
   * @brief Turn the response into SUCCESS or FAILURE
   * @param response The response of the service
   */
  virtual BT::NodeStatus onResponse(const Response &response) = 0;

  BT::NodeStatus onStart() override {
    if (!client_->wait_for_service(std::chrono::seconds(1))) {
      return fail(*this, pickplace_msgs::msg::ErrorCodes::SERVER_UNAVAILABLE,
                  service_name_ + " is not available");
    }
    auto request = std::make_shared<Request>();
    setRequest(*request);
    future_ = client_->async_send_request(request).future.share();
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override {
    executor_.spin_some();
    if (future_.wait_for(std::chrono::seconds(0)) !=
        std::future_status::ready) {
      return BT::NodeStatus::RUNNING;
    }
    return onResponse(*future_.get());
  }

  void onHalted() override {
    // a call cannot be taken back, only its answer is no longer waited for
    client_->prune_pending_requests();
  }

  rclcpp::Node::SharedPtr node_;
  std::string service_name_;

private:
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  typename rclcpp::Client<ServiceT>::SharedPtr client_;
  std::shared_future<typename Response::SharedPtr> future_;
};

} // namespace pickplace_cycle

#endif // PICKPLACE_CYCLE__ROS_SERVICE_NODE_HPP_
