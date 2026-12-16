// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#ifndef PICKPLACE_VIZ__CYCLE_TAB_HPP_
#define PICKPLACE_VIZ__CYCLE_TAB_HPP_

#include <QCheckBox>
#include <QComboBox>
#include <QElapsedTimer>
#include <QLabel>
#include <QListWidget>
#include <QPushButton>
#include <QSpinBox>
#include <QTableWidget>
#include <QTimer>
#include <QWidget>

#include <memory>

#include "pickplace_msgs/action/run_cycle.hpp"
#include "pickplace_viz/cycle_view.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace pickplace_viz {

/**
 * @brief Tab to run the pick-and-place cycle and watch it: progress, parts,
 * robot and alarms; with the emergency stop, reset and faults to test the
 * cycle's error handling (failed grips, no part present)
 */
class CycleTab : public QWidget {
  Q_OBJECT

public:
  /**
   * @brief A constructor for pickplace_viz::CycleTab
   * @param parent Parent widget
   */
  explicit CycleTab(QWidget *parent = nullptr);

  /**
   * @brief Talk to the cell through this node, e.g. the one of RViz
   * @param node Node for the clients and the view, spun by the caller
   */
  void setNode(const rclcpp::Node::SharedPtr &node);

private Q_SLOTS:
  void runCycle();
  void cancelCycle();
  void toggleEStop(bool pressed);
  void resetRobot();
  void failGrips();
  void setPartPresent(bool present);
  void refresh();

private:
  using RunCycle = pickplace_msgs::action::RunCycle;
  using GoalHandle = rclcpp_action::ClientGoalHandle<RunCycle>;

  void showResult(const GoalHandle::WrappedResult &result);
  void showStatus(const CycleState &state, bool active);
  void showRobot(const CycleState &state);
  void fetchPartPresent();
  void styleEStop();

  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Client<RunCycle>::SharedPtr cycle_client_;
  GoalHandle::SharedPtr goal_handle_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_pub_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr reset_client_;
  rclcpp::AsyncParametersClient::SharedPtr robot_params_;
  std::unique_ptr<CycleView> cycle_view_;
  bool running_ = false; // a run started here, until its result
  bool part_present_known_ = false;
  QElapsedTimer estop_clicked_;

  // the result of the last run started here, shown until the next one
  bool has_result_ = false;
  rclcpp_action::ResultCode result_code_ = rclcpp_action::ResultCode::UNKNOWN;
  RunCycle::Result result_;
  QString notice_; // e.g. a refused run
  const char *notice_color_ = nullptr;

  QLabel *connection_label_;
  QComboBox *method_box_;
  QPushButton *run_button_;
  QPushButton *cancel_button_;
  QLabel *status_label_;
  QTableWidget *parts_table_;
  QLabel *robot_label_;
  QPushButton *estop_button_;
  QPushButton *reset_button_;
  QSpinBox *fail_box_;
  QPushButton *fail_button_;
  QCheckBox *part_present_box_;
  QLabel *faults_label_;
  QListWidget *alarms_list_;
  QTimer *refresh_timer_;
};

} // namespace pickplace_viz

#endif // PICKPLACE_VIZ__CYCLE_TAB_HPP_
