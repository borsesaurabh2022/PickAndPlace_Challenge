// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#ifndef PICKPLACE_VIZ__CYCLE_VIEW_HPP_
#define PICKPLACE_VIZ__CYCLE_VIEW_HPP_

#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "action_msgs/msg/goal_status_array.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "pickplace_msgs/action/run_cycle.hpp"
#include "pickplace_msgs/msg/alarm.hpp"
#include "pickplace_msgs/msg/pick_targets.hpp"
#include "pickplace_msgs/msg/robot_state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.hpp"

namespace pickplace_viz {

/**
 * @brief What the cycle and the robot do, as the panel shows it
 */
struct CycleState {
  bool robot_seen = false; // a robot_state in the last second
  pickplace_msgs::msg::RobotState robot;
  int8_t run_status = action_msgs::msg::GoalStatus::STATUS_UNKNOWN;
  double run_seconds = 0.0; // since the run started, or its length
  int part_id = 0;
  std::string step;
  std::vector<std::pair<int, std::string>> parts; // id, state
  std::vector<std::string> alarms;                // newest first
};

/**
 * @brief Follows a pick-and-place run and shows it as TF frames: object_<id>
 * per part, on the table, in the gripper while it is held and at the place
 * position once placed; home and place from the cycle's parameters
 */
class CycleView {
public:
  /**
   * @brief A constructor for pickplace_viz::CycleView
   * @param node Node for the topics, spun by the caller
   */
  explicit CycleView(const rclcpp::Node::SharedPtr &node);

  /**
   * @brief A copy of the state, for the panel
   */
  CycleState state();

private:
  struct Part {
    std::string state;             // to pick, current, held, placed, skipped
    std::string frame;             // the part sits in this frame ...
    geometry_msgs::msg::Pose pose; // ... at this pose
    double held_offset = 0.0;      // m from the tool point to the table
  };

  void targetsCallback(const pickplace_msgs::msg::PickTargets &msg);
  void robotCallback(const pickplace_msgs::msg::RobotState &msg);
  void feedbackCallback(
      const pickplace_msgs::action::RunCycle::Impl::FeedbackMessage &msg);
  void statusCallback(const action_msgs::msg::GoalStatusArray &msg);
  void alarmCallback(const pickplace_msgs::msg::Alarm &msg);
  void fetchPoses();
  void publishTransforms();

  rclcpp::Node::SharedPtr node_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  rclcpp::AsyncParametersClient::SharedPtr cycle_params_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::mutex mutex_;
  std::string base_frame_ = "base_link";
  std::string tool_frame_ = "tool0";
  std::map<int, Part> parts_;
  pickplace_msgs::msg::RobotState robot_;
  rclcpp::Time robot_stamp_;
  bool holds_part_ = false;
  std::vector<std::string> alarms_;
  std::vector<uint8_t> goal_id_; // the run followed
  int8_t run_status_ = action_msgs::msg::GoalStatus::STATUS_UNKNOWN;
  rclcpp::Time run_start_;
  rclcpp::Time run_end_;
  int part_id_ = 0;
  std::string step_;
  bool poses_known_ = false; // asked for home and place
  bool poses_set_ = false;   // and got them
  geometry_msgs::msg::Pose home_;
  geometry_msgs::msg::Pose place_;
};

} // namespace pickplace_viz

#endif // PICKPLACE_VIZ__CYCLE_VIEW_HPP_
