// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#include "pickplace_viz/cycle_view.hpp"

#include <chrono>
#include <cmath>
#include <ctime>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "pickplace_msgs/msg/error_codes.hpp"

namespace pickplace_viz {

using action_msgs::msg::GoalStatus;
using ErrorCodes = pickplace_msgs::msg::ErrorCodes;
using RunCycle = pickplace_msgs::action::RunCycle;

namespace {

constexpr double kPlaceRadius = 0.03; // m: a part let go this near is placed
constexpr size_t kMaxAlarms = 50;

const rclcpp::Time kNever(0, 0, RCL_ROS_TIME);

/**
 * @brief Yaw of a tool-down pose, whose quaternion is (cos yaw/2, sin yaw/2,
 * 0, 0)
 */
double toolYaw(const geometry_msgs::msg::Quaternion &q) {
  return 2.0 * std::atan2(q.y, q.x);
}

geometry_msgs::msg::Pose onTable(double x, double y, double z, double yaw) {
  geometry_msgs::msg::Pose pose;
  pose.position.x = x;
  pose.position.y = y;
  pose.position.z = z;
  pose.orientation.z = std::sin(yaw / 2);
  pose.orientation.w = std::cos(yaw / 2);
  return pose;
}

/**
 * @brief A tool pose from the cycle's parameters: x, y, z (m), yaw (deg)
 */
geometry_msgs::msg::Pose toolDown(const std::vector<double> &values) {
  geometry_msgs::msg::Pose pose;
  pose.position.x = values[0];
  pose.position.y = values[1];
  pose.position.z = values[2];
  const double half = values[3] * M_PI / 360.0;
  pose.orientation.x = std::cos(half);
  pose.orientation.y = std::sin(half);
  return pose;
}

std::string clockTime(const builtin_interfaces::msg::Time &stamp) {
  const std::time_t seconds = stamp.sec;
  char text[16];
  std::strftime(text, sizeof(text), "%H:%M:%S", std::localtime(&seconds));
  return text;
}

bool terminal(int8_t status) {
  return status == GoalStatus::STATUS_SUCCEEDED ||
         status == GoalStatus::STATUS_CANCELED ||
         status == GoalStatus::STATUS_ABORTED;
}

} // namespace

CycleView::CycleView(const rclcpp::Node::SharedPtr &node)
    : node_(node), robot_stamp_(kNever), run_start_(kNever), run_end_(kNever) {
  // relative names: RViz started in the cell's namespace finds its nodes
  const auto latched = rclcpp::QoS(1).reliable().transient_local();
  subscriptions_.push_back(
      node_->create_subscription<pickplace_msgs::msg::PickTargets>(
          "pick_targets", latched,
          [this](const pickplace_msgs::msg::PickTargets &msg) {
            targetsCallback(msg);
          }));
  subscriptions_.push_back(
      node_->create_subscription<pickplace_msgs::msg::RobotState>(
          "robot_state", 10,
          [this](const pickplace_msgs::msg::RobotState &msg) {
            robotCallback(msg);
          }));
  // the action's own topics: a run started anywhere is followed
  subscriptions_.push_back(
      node_->create_subscription<RunCycle::Impl::FeedbackMessage>(
          "run_cycle/_action/feedback", 10,
          [this](const RunCycle::Impl::FeedbackMessage &msg) {
            feedbackCallback(msg);
          }));
  subscriptions_.push_back(
      node_->create_subscription<action_msgs::msg::GoalStatusArray>(
          "run_cycle/_action/status", latched,
          [this](const action_msgs::msg::GoalStatusArray &msg) {
            statusCallback(msg);
          }));
  subscriptions_.push_back(
      node_->create_subscription<pickplace_msgs::msg::Alarm>(
          "alarm", rclcpp::QoS(10).reliable().transient_local(),
          [this](const pickplace_msgs::msg::Alarm &msg) {
            alarmCallback(msg);
          }));

  cycle_params_ =
      std::make_shared<rclcpp::AsyncParametersClient>(node_, "cycle_node");
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*node_);
  timer_ = node_->create_wall_timer(std::chrono::milliseconds(50), [this] {
    fetchPoses();
    publishTransforms();
  });
}

CycleState CycleView::state() {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto now = node_->now();
  CycleState state;
  state.robot_seen =
      robot_stamp_.nanoseconds() > 0 && (now - robot_stamp_).seconds() < 1.0;
  state.robot = robot_;
  state.run_status = run_status_;
  if (run_start_.nanoseconds() > 0) {
    const auto end = run_end_.nanoseconds() > 0 ? run_end_ : now;
    state.run_seconds = (end - run_start_).seconds();
  }
  state.part_id = part_id_;
  state.step = step_;
  for (const auto &[id, part] : parts_) {
    state.parts.emplace_back(id, part.state);
  }
  state.alarms = alarms_;
  return state;
}

void CycleView::targetsCallback(const pickplace_msgs::msg::PickTargets &msg) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!msg.header.frame_id.empty()) {
    base_frame_ = msg.header.frame_id;
  }
  parts_.clear();
  for (const auto &target : msg.targets) {
    Part part;
    part.state = "to pick";
    part.frame = base_frame_;
    // on the table, z up, x along the long side
    part.pose = onTable(target.pick.position.x, target.pick.position.y, 0.0,
                        toolYaw(target.pick.orientation));
    part.held_offset = target.pick.position.z;
    parts_[target.detection.part_id] = part;
  }
}

void CycleView::feedbackCallback(const RunCycle::Impl::FeedbackMessage &msg) {
  std::lock_guard<std::mutex> lock(mutex_);
  part_id_ = msg.feedback.part_id;
  step_ = msg.feedback.step;
  auto part = parts_.find(part_id_);
  if (part != parts_.end() && part->second.state == "to pick") {
    part->second.state = "current";
  }
}

void CycleView::robotCallback(const pickplace_msgs::msg::RobotState &msg) {
  std::lock_guard<std::mutex> lock(mutex_);
  robot_ = msg;
  robot_stamp_ = node_->now();

  if (msg.holds_part && !holds_part_) {
    // gripped: the part rides in the gripper, its top at the tool point
    auto part = parts_.find(part_id_);
    if (part != parts_.end() && part->second.state == "current") {
      part->second.state = "held";
      part->second.frame = tool_frame_;
      part->second.pose = geometry_msgs::msg::Pose();
      part->second.pose.position.z = part->second.held_offset; // z points down
      part->second.pose.orientation.x = 1.0; // turned over: z up again
      part->second.pose.orientation.w = 0.0;
    }
  } else if (!msg.holds_part && holds_part_) {
    // let go: placed near the place pose, else back on the table
    const auto &tool = msg.tool_pose;
    for (auto &[id, part] : parts_) {
      if (part.state != "held") {
        continue;
      }
      const bool at_place =
          std::hypot(tool.position.x - place_.position.x,
                     tool.position.y - place_.position.y) < kPlaceRadius;
      part.state = at_place && poses_set_ ? "placed" : "current";
      part.frame = base_frame_;
      part.pose = onTable(tool.position.x, tool.position.y,
                          tool.position.z - part.held_offset,
                          toolYaw(tool.orientation));
    }
  }
  holds_part_ = msg.holds_part;
}

void CycleView::statusCallback(const action_msgs::msg::GoalStatusArray &msg) {
  if (msg.status_list.empty()) {
    return;
  }
  // the newest run
  const auto *newest = &msg.status_list.front();
  for (const auto &status : msg.status_list) {
    if (rclcpp::Time(status.goal_info.stamp) >
        rclcpp::Time(newest->goal_info.stamp)) {
      newest = &status;
    }
  }
  std::lock_guard<std::mutex> lock(mutex_);
  const std::vector<uint8_t> goal_id(newest->goal_info.goal_id.uuid.begin(),
                                     newest->goal_info.goal_id.uuid.end());
  if (goal_id != goal_id_) {
    goal_id_ = goal_id;
    run_start_ = rclcpp::Time(newest->goal_info.stamp);
    run_end_ = kNever;
    part_id_ = 0;
    step_.clear();
  }
  run_status_ = newest->status;
  if (terminal(run_status_) && run_end_.nanoseconds() == 0) {
    run_end_ = node_->now();
  }
}

void CycleView::alarmCallback(const pickplace_msgs::msg::Alarm &msg) {
  std::lock_guard<std::mutex> lock(mutex_);
  alarms_.insert(alarms_.begin(), clockTime(msg.header.stamp) + "  " +
                                      msg.message + " (" +
                                      std::to_string(msg.code) + ")");
  if (alarms_.size() > kMaxAlarms) {
    alarms_.pop_back();
  }
  // a skipped part of this run, not one of an earlier run kept by the topic
  auto part = parts_.find(msg.part_id);
  if (msg.code == ErrorCodes::GRIP_FAILED && part != parts_.end() &&
      run_start_.nanoseconds() > 0 &&
      rclcpp::Time(msg.header.stamp) >= run_start_) {
    part->second.state = "skipped";
  }
}

void CycleView::fetchPoses() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (poses_known_ || !cycle_params_->service_is_ready()) {
      return;
    }
    poses_known_ = true; // asked once; again if the answer is not usable
  }
  cycle_params_->get_parameters(
      {"home_pose", "place_pose"},
      [this](std::shared_future<std::vector<rclcpp::Parameter>> future) {
        const auto params = future.get();
        std::lock_guard<std::mutex> lock(mutex_);
        if (params.size() != 2 || params[0].as_double_array().size() != 4 ||
            params[1].as_double_array().size() != 4) {
          poses_known_ = false;
          return;
        }
        home_ = toolDown(params[0].as_double_array());
        place_ = toolDown(params[1].as_double_array());
        poses_set_ = true;
      });
}

void CycleView::publishTransforms() {
  std::vector<geometry_msgs::msg::TransformStamped> transforms;
  const auto stamp = node_->now();
  auto add = [&](const std::string &parent, const std::string &child,
                 const geometry_msgs::msg::Pose &pose) {
    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = stamp;
    transform.header.frame_id = parent;
    transform.child_frame_id = child;
    transform.transform.translation.x = pose.position.x;
    transform.transform.translation.y = pose.position.y;
    transform.transform.translation.z = pose.position.z;
    transform.transform.rotation = pose.orientation;
    transforms.push_back(transform);
  };
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (poses_set_) {
      add(base_frame_, "home", home_);
      add(base_frame_, "place", place_);
    }
    for (const auto &[id, part] : parts_) {
      add(part.frame, "object_" + std::to_string(id), part.pose);
    }
  }
  if (!transforms.empty()) {
    tf_broadcaster_->sendTransform(transforms);
  }
}

} // namespace pickplace_viz
