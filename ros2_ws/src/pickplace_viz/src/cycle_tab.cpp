// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#include "pickplace_viz/cycle_tab.hpp"

#include <QGroupBox>
#include <QHBoxLayout>
#include <QPointer>
#include <QSignalBlocker>
#include <QVBoxLayout>

#include <cmath>
#include <string>
#include <vector>

#include "pickplace_msgs/msg/error_codes.hpp"
#include "pickplace_viz/error_codes.hpp"
#include "pickplace_viz/service_call.hpp"
#include "pickplace_viz/widgets.hpp"

namespace pickplace_viz {

using action_msgs::msg::GoalStatus;
using ErrorCodes = pickplace_msgs::msg::ErrorCodes;
using Trigger = std_srvs::srv::Trigger;

namespace {

constexpr int kResetTimeoutMs = 3000;

const char *stateColor(const std::string &state) {
  if (state == "placed") {
    return kGreen;
  }
  if (state == "skipped") {
    return kRed;
  }
  if (state == "current" || state == "held") {
    return kOrange;
  }
  return kGrey;
}

QString statusName(int8_t status) {
  switch (status) {
  case GoalStatus::STATUS_ACCEPTED:
  case GoalStatus::STATUS_EXECUTING:
    return "running";
  case GoalStatus::STATUS_CANCELING:
    return "cancelling";
  case GoalStatus::STATUS_SUCCEEDED:
    return "SUCCEEDED";
  case GoalStatus::STATUS_CANCELED:
    return "CANCELED";
  case GoalStatus::STATUS_ABORTED:
    return "ABORTED";
  default:
    return "-";
  }
}

} // namespace

CycleTab::CycleTab(QWidget *parent) : QWidget(parent) {
  connection_label_ = new QLabel;
  connection_label_->setWordWrap(true);

  // the run
  method_box_ = new QComboBox;
  method_box_->addItems({"threshold", "edges"});
  run_button_ = new QPushButton("Run cycle");
  run_button_->setEnabled(false);
  cancel_button_ = new QPushButton("Cancel");
  cancel_button_->setEnabled(false);
  progress_label_ = new QLabel("No run yet");
  result_label_ = new QLabel;
  result_label_->setWordWrap(true);
  parts_table_ = makeTable({"Part", "State"});
  parts_table_->setMaximumHeight(170);
  auto *run_row = new QHBoxLayout;
  run_row->addWidget(new QLabel("Method"));
  run_row->addWidget(method_box_, 1);
  run_row->addWidget(run_button_);
  run_row->addWidget(cancel_button_);
  auto *run_box = new QGroupBox("Run");
  auto *run_layout = new QVBoxLayout(run_box);
  run_layout->addLayout(run_row);
  run_layout->addWidget(progress_label_);
  run_layout->addWidget(result_label_);
  run_layout->addWidget(parts_table_);

  // the robot
  tool_label_ = new QLabel("Tool: -");
  robot_label_ = new QLabel("Gripper: -");
  auto *robot_box = new QGroupBox("Robot");
  auto *robot_layout = new QVBoxLayout(robot_box);
  robot_layout->addWidget(tool_label_);
  robot_layout->addWidget(robot_label_);

  // the emergency stop, and faults the cycle has to handle
  estop_button_ = new QPushButton;
  estop_button_->setCheckable(true);
  estop_button_->setMinimumHeight(44);
  reset_button_ = new QPushButton("Reset");
  fail_box_ = new QSpinBox;
  fail_box_->setRange(1, 9);
  fail_box_->setValue(3);
  fail_button_ = new QPushButton("Fail next grips");
  part_present_box_ = new QCheckBox("Part present (wait for part)");
  part_present_box_->setChecked(true);
  faults_label_ = new QLabel;
  faults_label_->setWordWrap(true);
  auto *stop_row = new QHBoxLayout;
  stop_row->addWidget(estop_button_, 1);
  stop_row->addWidget(reset_button_);
  auto *fail_row = new QHBoxLayout;
  fail_row->addWidget(fail_box_);
  fail_row->addWidget(fail_button_, 1);
  auto *faults_box = new QGroupBox("Emergency stop and faults");
  auto *faults_layout = new QVBoxLayout(faults_box);
  faults_layout->addLayout(stop_row);
  faults_layout->addLayout(fail_row);
  faults_layout->addWidget(part_present_box_);
  faults_layout->addWidget(faults_label_);

  alarms_list_ = new QListWidget;
  alarms_list_->setWordWrap(true); // long alarms on more lines, not cut off
  auto *alarms_box = new QGroupBox("Alarms");
  auto *alarms_layout = new QVBoxLayout(alarms_box);
  alarms_layout->addWidget(alarms_list_);

  auto *layout = new QVBoxLayout(this);
  layout->addWidget(connection_label_);
  layout->addWidget(run_box);
  layout->addWidget(robot_box);
  layout->addWidget(faults_box);
  layout->addWidget(alarms_box, 1);
  layout->addWidget(hintLabel(
      QString(kTableLegend) +
      "<br>&bull; <b>object_&lt;id&gt;</b>: a part, moves with the gripper"));

  setStatus(connection_label_, "cycle_node, robot_node: not connected", kGrey);
  styleEStop();

  connect(run_button_, &QPushButton::clicked, this, &CycleTab::runCycle);
  connect(cancel_button_, &QPushButton::clicked, this, &CycleTab::cancelCycle);
  connect(estop_button_, &QPushButton::toggled, this, &CycleTab::toggleEStop);
  connect(reset_button_, &QPushButton::clicked, this, &CycleTab::resetRobot);
  connect(fail_button_, &QPushButton::clicked, this, &CycleTab::failGrips);
  connect(part_present_box_, &QCheckBox::toggled, this,
          &CycleTab::setPartPresent);
  refresh_timer_ = new QTimer(this);
  connect(refresh_timer_, &QTimer::timeout, this, &CycleTab::refresh);
}

void CycleTab::setNode(const rclcpp::Node::SharedPtr &node) {
  node_ = node;
  // relative names: RViz started in the cell's namespace finds its nodes
  cycle_client_ = rclcpp_action::create_client<RunCycle>(node_, "run_cycle");
  estop_pub_ = node_->create_publisher<std_msgs::msg::Bool>("estop", 10);
  reset_client_ = node_->create_client<Trigger>("reset");
  robot_params_ =
      std::make_shared<rclcpp::AsyncParametersClient>(node_, "robot_node");
  cycle_view_ = std::make_unique<CycleView>(node_);
  refresh_timer_->start(100);
}

void CycleTab::runCycle() {
  RunCycle::Goal goal;
  goal.method = method_box_->currentText().toStdString();
  running_ = true;
  run_button_->setEnabled(false);
  setStatus(result_label_, "Starting the cycle ...", kGrey);

  QPointer<CycleTab> self(this);
  auto options = rclcpp_action::Client<RunCycle>::SendGoalOptions();
  options.goal_response_callback = [self](GoalHandle::SharedPtr handle) {
    QMetaObject::invokeMethod(
        self,
        [self, handle] {
          if (!self) {
            return;
          }
          if (!handle) {
            self->running_ = false;
            setStatus(self->result_label_,
                      "Run refused: is another run going on?", kRed);
            return;
          }
          self->goal_handle_ = handle;
          setStatus(self->result_label_, "", kGrey);
        },
        Qt::QueuedConnection);
  };
  options.result_callback = [self](const GoalHandle::WrappedResult &result) {
    QMetaObject::invokeMethod(
        self,
        [self, result] {
          if (self) {
            self->showResult(result);
          }
        },
        Qt::QueuedConnection);
  };
  cycle_client_->async_send_goal(goal, options);
}

void CycleTab::cancelCycle() {
  if (goal_handle_) {
    cycle_client_->async_cancel_goal(goal_handle_);
    setStatus(result_label_, "Cancelling ...", kGrey);
  }
}

void CycleTab::showResult(const GoalHandle::WrappedResult &result) {
  running_ = false;
  goal_handle_.reset();
  const auto &outcome = *result.result;
  const auto message = QString::fromStdString(outcome.message);
  switch (result.code) {
  case rclcpp_action::ResultCode::SUCCEEDED:
    setStatus(result_label_, "SUCCEEDED: " + message, kGreen);
    break;
  case rclcpp_action::ResultCode::CANCELED:
    setStatus(result_label_, "CANCELED: " + message, kOrange);
    break;
  default:
    setStatus(result_label_,
              "ABORTED " + errorText(outcome.error_code, outcome.message),
              kRed);
  }
}

void CycleTab::toggleEStop(bool pressed) {
  std_msgs::msg::Bool msg;
  msg.data = pressed;
  estop_pub_->publish(msg);
  estop_clicked_.restart();
  styleEStop();
  setStatus(faults_label_,
            pressed ? "Emergency stop pressed"
                    : "Emergency stop released: Reset enables motion again",
            pressed ? kRed : kOrange);
}

void CycleTab::styleEStop() {
  if (estop_button_->isChecked()) {
    estop_button_->setText("E-STOP PRESSED  (click to release)");
    estop_button_->setStyleSheet(
        "QPushButton { background-color: #c62828; color: white; "
        "font-weight: bold; }");
  } else {
    estop_button_->setText("EMERGENCY STOP");
    estop_button_->setStyleSheet(
        "QPushButton { color: #c62828; font-weight: bold; border: 2px solid "
        "#c62828; border-radius: 4px; }");
  }
}

void CycleTab::resetRobot() {
  callService<Trigger>(
      this, reset_client_, std::make_shared<Trigger::Request>(),
      kResetTimeoutMs,
      [this](const Trigger::Response &response) {
        setStatus(faults_label_,
                  "Reset: " + QString::fromStdString(response.message),
                  response.success ? kGreen : kRed);
      },
      [this] { setStatus(faults_label_, "No answer from reset", kRed); });
}

void CycleTab::failGrips() {
  const int count = fail_box_->value();
  QPointer<CycleTab> self(this);
  robot_params_->set_parameters(
      {rclcpp::Parameter("grip_results", std::vector<bool>(count, false))},
      [self, count](auto future) {
        const bool done = !future.get().empty() && future.get()[0].successful;
        QMetaObject::invokeMethod(
            self,
            [self, count, done] {
              if (self) {
                setStatus(self->faults_label_,
                          done ? QString("The next %1 grips fail").arg(count)
                               : QString("robot_node refused grip_results"),
                          done ? kOrange : kRed);
              }
            },
            Qt::QueuedConnection);
      });
}

void CycleTab::setPartPresent(bool present) {
  QPointer<CycleTab> self(this);
  robot_params_->set_parameters(
      {rclcpp::Parameter("part_present", present)},
      [self, present](auto future) {
        const bool done = !future.get().empty() && future.get()[0].successful;
        QMetaObject::invokeMethod(
            self,
            [self, present, done] {
              if (self) {
                setStatus(self->faults_label_,
                          done ? (present ? "Part present"
                                          : "No part present: the cycle "
                                            "waits, then times out")
                               : "robot_node refused part_present",
                          done ? (present ? kGreen : kOrange) : kRed);
              }
            },
            Qt::QueuedConnection);
      });
}

void CycleTab::fetchPartPresent() {
  if (part_present_known_ || !robot_params_->service_is_ready()) {
    return;
  }
  part_present_known_ = true;
  QPointer<CycleTab> self(this);
  robot_params_->get_parameters(
      {"part_present"},
      [self](std::shared_future<std::vector<rclcpp::Parameter>> future) {
        const auto params = future.get();
        if (params.size() != 1) {
          return;
        }
        const bool present = params[0].as_bool();
        QMetaObject::invokeMethod(
            self,
            [self, present] {
              if (self) {
                const QSignalBlocker block(self->part_present_box_);
                self->part_present_box_->setChecked(present);
              }
            },
            Qt::QueuedConnection);
      });
}

void CycleTab::refresh() {
  const auto state = cycle_view_->state();
  const bool cycle_ready = cycle_client_->action_server_is_ready();

  // connection
  if (cycle_ready && state.robot_seen) {
    setStatus(connection_label_, "cycle_node, robot_node: connected", kGreen);
  } else {
    QStringList missing;
    if (!cycle_ready) {
      missing << "cycle_node";
    }
    if (!state.robot_seen) {
      missing << "robot_node";
    }
    setStatus(connection_label_,
              missing.join(", ") + ": not running, start cell.launch.py",
              kGrey);
    part_present_known_ = false;
  }
  if (state.robot_seen) {
    fetchPartPresent();
  }

  // the run, also one started elsewhere, e.g. with ros2 action send_goal
  const bool active = state.run_status == GoalStatus::STATUS_ACCEPTED ||
                      state.run_status == GoalStatus::STATUS_EXECUTING ||
                      state.run_status == GoalStatus::STATUS_CANCELING;
  run_button_->setEnabled(cycle_ready && !running_ && !active);
  cancel_button_->setEnabled(goal_handle_ != nullptr);
  if (active) {
    QString text = QString("Running, %1 s").arg(state.run_seconds, 0, 'f', 1);
    if (state.part_id > 0) {
      text += QString(": part %1, %2")
                  .arg(state.part_id)
                  .arg(QString::fromStdString(state.step));
    } else if (!state.step.empty()) {
      text += ": " + QString::fromStdString(state.step);
    }
    setStatus(progress_label_, text, kOrange);
  } else if (state.run_status != GoalStatus::STATUS_UNKNOWN) {
    setStatus(progress_label_,
              QString("Last run %1 after %2 s")
                  .arg(statusName(state.run_status))
                  .arg(state.run_seconds, 0, 'f', 1),
              state.run_status == GoalStatus::STATUS_SUCCEEDED ? kGreen : kRed);
  }

  parts_table_->setRowCount(static_cast<int>(state.parts.size()));
  for (int row = 0; row < parts_table_->rowCount(); ++row) {
    const auto &[id, part_state] = state.parts[row];
    parts_table_->setItem(row, 0, cell(QString::number(id)));
    parts_table_->setItem(
        row, 1,
        cell(QString::fromStdString(part_state), stateColor(part_state)));
  }

  // the robot
  if (state.robot_seen) {
    const auto &tool = state.robot.tool_pose;
    const double yaw =
        2.0 * std::atan2(tool.orientation.y, tool.orientation.x) * 180.0 / M_PI;
    tool_label_->setText(QString("Tool x %1, y %2, z %3 mm, yaw %4°%5")
                             .arg(tool.position.x * 1000, 0, 'f', 1)
                             .arg(tool.position.y * 1000, 0, 'f', 1)
                             .arg(tool.position.z * 1000, 0, 'f', 1)
                             .arg(yaw, 0, 'f', 1)
                             .arg(state.robot.moving ? ", moving" : ""));
    QString gripper = "Gripper open";
    if (state.robot.gripper_closed) {
      gripper = state.robot.holds_part ? "Gripper closed, holding a part"
                                       : "Gripper closed, empty";
    }
    if (state.robot.estop_active) {
      setStatus(robot_label_, gripper + "  |  EMERGENCY STOP", kRed);
    } else if (state.robot.reset_required) {
      setStatus(robot_label_, gripper + "  |  reset required", kOrange);
    } else {
      robot_label_->setText(gripper);
      robot_label_->setStyleSheet(""); // the theme's text colour
    }
    // follow a stop pressed elsewhere, not just clicked here
    if (estop_button_->isChecked() != state.robot.estop_active &&
        (!estop_clicked_.isValid() || estop_clicked_.elapsed() > 1000)) {
      const QSignalBlocker block(estop_button_);
      estop_button_->setChecked(state.robot.estop_active);
      styleEStop();
    }
  }

  // alarms, newest first
  if (alarms_list_->count() != static_cast<int>(state.alarms.size()) ||
      (!state.alarms.empty() &&
       alarms_list_->item(0)->text().toStdString() != state.alarms.front())) {
    alarms_list_->clear();
    for (const auto &alarm : state.alarms) {
      auto *item = new QListWidgetItem(QString::fromStdString(alarm));
      item->setForeground(QColor(kRed));
      alarms_list_->addItem(item);
    }
  }
}

} // namespace pickplace_viz
