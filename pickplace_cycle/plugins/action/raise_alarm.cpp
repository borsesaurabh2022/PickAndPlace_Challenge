// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#include <cstdint>
#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "pickplace_cycle/plugins/action/raise_alarm.hpp"

namespace pickplace_cycle {

RaiseAlarm::RaiseAlarm(const std::string &name, const BT::NodeConfig &config)
    : BT::SyncActionNode(name, config) {
  node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
  // the last alarms stay available to an operator panel that connects later
  publisher_ = node_->create_publisher<pickplace_msgs::msg::Alarm>(
      "alarm", rclcpp::QoS(10).reliable().transient_local());
}

BT::PortsList RaiseAlarm::providedPorts() {
  return {BT::InputPort<uint16_t>(
              "code", "One of pickplace_msgs/ErrorCodes, e.g. 502 GRIP_FAILED"),
          BT::InputPort<std::string>("message", "What happened to the part")};
}

BT::NodeStatus RaiseAlarm::tick() {
  auto code = getInput<uint16_t>("code");
  auto message = getInput<std::string>("message");
  if (!code || !message) {
    throw BT::RuntimeError(name(), ": needs code and message");
  }
  pickplace_msgs::msg::Alarm alarm;
  alarm.header.stamp = node_->now();
  alarm.code = code.value();
  alarm.part_id = config().blackboard->get<int>("part_id");
  // part 0: no part was being handled yet
  alarm.message = alarm.part_id == 0 ? message.value()
                                     : "Part " + std::to_string(alarm.part_id) +
                                           ": " + message.value();
  publisher_->publish(alarm);
  RCLCPP_ERROR(node_->get_logger(), "ALARM %u: %s", alarm.code,
               alarm.message.c_str());
  return BT::NodeStatus::SUCCESS;
}

} // namespace pickplace_cycle

BT_REGISTER_NODES(factory) {
  factory.registerNodeType<pickplace_cycle::RaiseAlarm>("RaiseAlarm");
}
