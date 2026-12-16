// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#include <chrono>
#include <cmath>
#include <csignal>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "ament_index_cpp/get_package_prefix.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "pickplace_cycle/cycle_node.hpp"
#include "pickplace_msgs/msg/error_codes.hpp"

namespace pickplace_cycle {

using pickplace_msgs::msg::ErrorCodes;

namespace {

/**
 * @brief Pose of a tool pointing straight down (roll 180 deg, pitch 0)
 * @param values x, y, z in m and yaw in deg
 */
geometry_msgs::msg::Pose toolDownPose(const std::vector<double> &values) {
  if (values.size() != 4) {
    throw std::invalid_argument("a pose needs x, y, z in m and yaw in deg");
  }
  geometry_msgs::msg::Pose pose;
  pose.position.x = values[0];
  pose.position.y = values[1];
  pose.position.z = values[2];
  const double half_yaw = values[3] * M_PI / 180.0 / 2.0;
  pose.orientation.x = std::cos(half_yaw);
  pose.orientation.y = std::sin(half_yaw);
  pose.orientation.z = 0.0;
  pose.orientation.w = 0.0;
  return pose;
}

} // namespace

StepLogger::StepLogger(BT::TreeNode *root, BT::Blackboard::Ptr blackboard,
                       const rclcpp::Logger &logger)
    : BT::StatusChangeLogger(root), blackboard_(blackboard), logger_(logger) {}

void StepLogger::callback(BT::Duration /*timestamp*/, const BT::TreeNode &node,
                          BT::NodeStatus prev_status, BT::NodeStatus status) {
  std::lock_guard<std::mutex> lock(mutex_);
  // a step is an action of the tree, not a script that only keeps count;
  // conditions are checked often (the E-stop on every tick) and report their
  // failures themselves
  const bool step = node.type() == BT::NodeType::ACTION &&
                    node.registrationName() != "Script";
  if (step && prev_status == BT::NodeStatus::IDLE) {
    step_ = node.name();
    RCLCPP_INFO(logger_, "-> %s", step_.c_str());
  }
  // the tree names the two ways a part can end "Place part" and "Skip part"
  if (status == BT::NodeStatus::SUCCESS && node.name() == "Place part") {
    ++parts_placed_;
  } else if (status == BT::NodeStatus::SUCCESS && node.name() == "Skip part") {
    skipped_parts_.push_back(blackboard_->get<int>("part_id"));
  }
}

void StepLogger::reset() {
  std::lock_guard<std::mutex> lock(mutex_);
  step_.clear();
  parts_placed_ = 0;
  skipped_parts_.clear();
}

std::string StepLogger::step() {
  std::lock_guard<std::mutex> lock(mutex_);
  return step_;
}

unsigned StepLogger::parts_placed() {
  std::lock_guard<std::mutex> lock(mutex_);
  return parts_placed_;
}

std::vector<int> StepLogger::skipped_parts() {
  std::lock_guard<std::mutex> lock(mutex_);
  return skipped_parts_;
}

CycleNode::CycleNode() : rclcpp::Node("cycle_node") {
  tree_file_ = declare_parameter<std::string>("tree_file", "");
  plugins_ = declare_parameter<std::vector<std::string>>(
      "plugins",
      {"pickplace_get_pick_targets_action_bt_node",
       "pickplace_wait_for_part_action_bt_node",
       "pickplace_target_poses_action_bt_node",
       "pickplace_move_to_action_bt_node", "pickplace_gripper_action_bt_node",
       "pickplace_raise_alarm_action_bt_node",
       "pickplace_holds_part_condition_bt_node",
       "pickplace_last_error_is_condition_bt_node",
       "pickplace_estop_released_condition_bt_node"});
  home_ = toolDownPose(declare_parameter<std::vector<double>>(
      "home_pose", {0.2, 0.2, 0.25, 0.0}));
  place_ = toolDownPose(declare_parameter<std::vector<double>>(
      "place_pose", {0.25, 0.2, 0.02, 0.0}));
  place_above_ = place_;
  place_above_.position.z +=
      declare_parameter<double>("place_approach_offset_mm", 50.0) / 1000.0;
  part_timeout_s_ = declare_parameter<double>("part_timeout_s", 3.0);
  tick_rate_ = declare_parameter<double>("tick_rate", 50.0);
  if (tree_file_.empty()) {
    tree_file_ =
        ament_index_cpp::get_package_share_directory("pickplace_cycle") +
        "/behavior_trees/pick_and_place.xml";
  }
}

void CycleNode::init() {
  // everything the steps of the tree share
  blackboard_ = BT::Blackboard::create();
  blackboard_->set<rclcpp::Node::SharedPtr>("node", shared_from_this());
  blackboard_->set("home", home_);
  blackboard_->set("place", place_);
  blackboard_->set("place_above", place_above_);
  blackboard_->set("part_timeout", part_timeout_s_);
  blackboard_->set<std::string>("method", "threshold");
  blackboard_->set<int>("part_id", 0);
  blackboard_->set<uint16_t>("error_code", ErrorCodes::NONE);
  blackboard_->set<std::string>("error_message", "");

  const std::string lib_dir =
      ament_index_cpp::get_package_prefix("pickplace_cycle") + "/lib/";
  for (const auto &plugin : plugins_) {
    factory_.registerFromPlugin(lib_dir + "lib" + plugin + ".so");
  }
  tree_ = factory_.createTreeFromFile(tree_file_, blackboard_);
  step_logger_ =
      std::make_unique<StepLogger>(tree_.rootNode(), blackboard_, get_logger());

  using std::placeholders::_1;
  using std::placeholders::_2;
  server_ = rclcpp_action::create_server<RunCycle>(
      this, "run_cycle", std::bind(&CycleNode::handleGoal, this, _1, _2),
      std::bind(&CycleNode::handleCancel, this, _1),
      std::bind(&CycleNode::handleAccepted, this, _1));
  RCLCPP_INFO(get_logger(), "Cycle ready: %s", tree_file_.c_str());
}

rclcpp_action::GoalResponse
CycleNode::handleGoal(const rclcpp_action::GoalUUID & /*uuid*/,
                      std::shared_ptr<const RunCycle::Goal> /*goal*/) {
  if (running_.exchange(true)) {
    RCLCPP_ERROR(get_logger(), "run_cycle rejected: a cycle is running");
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse
CycleNode::handleCancel(const std::shared_ptr<GoalHandle> /*goal_handle*/) {
  return rclcpp_action::CancelResponse::ACCEPT;
}

void CycleNode::handleAccepted(const std::shared_ptr<GoalHandle> goal_handle) {
  std::thread([this, goal_handle]() { execute(goal_handle); }).detach();
}

void CycleNode::execute(const std::shared_ptr<GoalHandle> goal_handle) {
  const std::string method = goal_handle->get_goal()->method;
  blackboard_->set<std::string>("method", method);
  blackboard_->set<int>("part_id", 0);
  blackboard_->set<uint16_t>("error_code", ErrorCodes::NONE);
  blackboard_->set<std::string>("error_message", "");
  step_logger_->reset();
  RCLCPP_INFO(get_logger(), "Cycle started, method %s", method.c_str());

  auto feedback = std::make_shared<RunCycle::Feedback>();
  auto result = std::make_shared<RunCycle::Result>();
  rclcpp::Rate rate(tick_rate_);
  BT::NodeStatus status = BT::NodeStatus::RUNNING;
  try {
    while (rclcpp::ok() && status == BT::NodeStatus::RUNNING) {
      if (goal_handle->is_canceling()) {
        tree_.haltTree();
        fillCounts(*result);
        result->message = "Cycle cancelled, " + summary(*result);
        RCLCPP_WARN(get_logger(), "%s", result->message.c_str());
        goal_handle->canceled(result);
        running_ = false;
        return;
      }
      status = tree_.tickOnce();
      const int part_id = blackboard_->get<int>("part_id");
      const std::string step = step_logger_->step();
      if (part_id != feedback->part_id || step != feedback->step) {
        feedback->part_id = part_id;
        feedback->step = step;
        goal_handle->publish_feedback(feedback);
      }
      rate.sleep();
    }
  } catch (const std::exception &error) {
    // a broken tree or step configuration, e.g. a missing port
    status = BT::NodeStatus::FAILURE;
    blackboard_->set<std::string>("error_message", error.what());
    RCLCPP_ERROR(get_logger(), "%s", error.what());
  }
  tree_.haltTree();

  fillCounts(*result);
  if (!rclcpp::ok()) {
    RCLCPP_WARN(get_logger(), "Cycle stopped by shutdown, %s",
                summary(*result).c_str());
    try {
      goal_handle->abort(result); // ends the goal; the result can no longer
                                  // be sent and throws
    } catch (const std::runtime_error &) {
    }
    running_ = false;
    return;
  }
  if (status == BT::NodeStatus::SUCCESS && result->skipped_parts.empty()) {
    result->error_code = ErrorCodes::NONE;
    result->message = summary(*result);
    RCLCPP_INFO(get_logger(), "Cycle finished: %s", result->message.c_str());
    goal_handle->succeed(result);
  } else if (status == BT::NodeStatus::SUCCESS) {
    // every part was handled, but not every part placed: the goal is not met
    result->error_code = ErrorCodes::GRIP_FAILED;
    result->message = summary(*result);
    RCLCPP_ERROR(get_logger(), "Cycle finished with skipped parts: %s",
                 result->message.c_str());
    goal_handle->abort(result);
  } else {
    result->error_code = blackboard_->get<uint16_t>("error_code");
    const auto error = blackboard_->get<std::string>("error_message");
    result->message =
        (error.empty() ? "Cycle stopped" : error) + ", " + summary(*result);
    RCLCPP_ERROR(get_logger(), "Cycle failed: %s", result->message.c_str());
    goal_handle->abort(result);
  }
  running_ = false;
}

void CycleNode::close() {
  // the run thread leaves its loop once rclcpp is shut down
  for (int i = 0; running_ && i < 50; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  server_.reset();
  step_logger_.reset();
  tree_ = BT::Tree();
  blackboard_.reset();
}

void CycleNode::fillCounts(RunCycle::Result &result) {
  result.parts_placed = step_logger_->parts_placed();
  result.skipped_parts = step_logger_->skipped_parts();
  result.parts_skipped = result.skipped_parts.size();
}

std::string CycleNode::summary(const RunCycle::Result &result) {
  std::string text = std::to_string(result.parts_placed) + " parts placed";
  if (!result.skipped_parts.empty()) {
    text += ", " + std::to_string(result.parts_skipped) + " skipped: part";
    for (size_t i = 0; i < result.skipped_parts.size(); ++i) {
      text += (i == 0 ? " " : ", ") + std::to_string(result.skipped_parts[i]);
    }
    text += " (not gripped)";
  }
  return text;
}

} // namespace pickplace_cycle

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<pickplace_cycle::CycleNode>();
  try {
    node->init();
  } catch (const std::exception &error) {
    RCLCPP_FATAL(node->get_logger(), "%s, shutting down", error.what());
    rclcpp::shutdown();
    node->close();
    return 1;
  }
  rclcpp::spin(node);
  // ros2 launch forwards Ctrl+C a second time: it must not cut the shutdown
  std::signal(SIGINT, SIG_IGN);
  rclcpp::shutdown();
  std::signal(SIGINT, SIG_IGN); // shutdown restored the default handler
  node->close();
  node.reset(); // destroyed before the middleware is unloaded at exit
  return 0;
}
