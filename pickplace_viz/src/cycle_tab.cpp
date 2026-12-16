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
constexpr int kAlarmLines = 4;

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

/**
 * @brief Why a run stopped, in a few words
 */
QString reason(const pickplace_msgs::action::RunCycle::Result &result) {
  switch (result.error_code) {
  case ErrorCodes::GRIP_FAILED: {
    QStringList ids;
    for (const int id : result.skipped_parts) {
      ids << QString::number(id);
    }
    return QString("part%1 %2 not gripped, skipped")
        .arg(ids.size() == 1 ? "" : "s", ids.join(", "));
  }
  case ErrorCodes::EMERGENCY_STOP:
    return "emergency stop";
  case ErrorCodes::RESET_REQUIRED:
    return "reset required after the emergency stop";
  case ErrorCodes::PART_TIMEOUT:
    return "no part present (timeout)";
  case ErrorCodes::POSE_UNREACHABLE:
    return "a pose is out of reach";
  case ErrorCodes::SERVER_UNAVAILABLE:
    return "a node of the cell is not running";
  default:
    return codeName(result.error_code);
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
  status_label_ = new QLabel;
  status_label_->setWordWrap(true);
  parts_table_ = makeTable({"Part", "State"});
  parts_table_->setMaximumHeight(170);
  robot_label_ = new QLabel;
  robot_label_->setWordWrap(true);
  auto *run_row = new QHBoxLayout;
  run_row->addWidget(new QLabel("Method"));
  run_row->addWidget(method_box_, 1);
  run_row->addWidget(run_button_);
  run_row->addWidget(cancel_button_);
  auto *run_box = new QGroupBox("Run");
  auto *run_layout = new QVBoxLayout(run_box);
  run_layout->addLayout(run_row);
  run_layout->addWidget(status_label_);
  run_layout->addWidget(parts_table_);
  run_layout->addWidget(robot_label_);

  // the emergency stop, and faults the cycle has to handle
  estop_button_ = new QPushButton;
  estop_button_->setCheckable(true);
  estop_button_->setMinimumHeight(44);
  reset_button_ = new QPushButton("Reset");
  reset_button_->setEnabled(false);
  fail_box_ = new QSpinBox;
  fail_box_->setRange(1, 9);
  fail_box_->setValue(3);
  fail_button_ = new QPushButton("Fail next grips");
  part_present_box_ = new QCheckBox("Part present");
  part_present_box_->setChecked(true);
  faults_label_ = new QLabel;
  faults_label_->setWordWrap(true);
  auto *stop_row = new QHBoxLayout;
  stop_row->addWidget(estop_button_, 1);
  stop_row->addWidget(reset_button_);
  auto *fault_row = new QHBoxLayout;
  fault_row->addWidget(fail_box_);
  fault_row->addWidget(fail_button_, 1);
  fault_row->addWidget(part_present_box_);
  auto *faults_box = new QGroupBox("Emergency stop and faults");
  auto *faults_layout = new QVBoxLayout(faults_box);
  faults_layout->addLayout(stop_row);
  faults_layout->addLayout(fault_row);
  faults_layout->addWidget(faults_label_);

  alarms_list_ = new QListWidget;
  alarms_list_->setWordWrap(true);
  alarms_list_->setMaximumHeight(
      alarms_list_->fontMetrics().height() * kAlarmLines + 8);
  auto *alarms_box = new QGroupBox("Alarms");
  auto *alarms_layout = new QVBoxLayout(alarms_box);
  alarms_layout->addWidget(alarms_list_);

  auto *layout = new QVBoxLayout(this);
  layout->addWidget(connection_label_);
  layout->addWidget(run_box);
  layout->addWidget(faults_box);
  layout->addWidget(alarms_box);
  layout->addStretch(1);
  layout->addWidget(hintLabel(
      QString(kTableLegend) +
      "<br>&bull; <b>object_&lt;id&gt;</b>: a part, moves with the gripper"));

  setStatus(connection_label_,
            "Not running: cycle_node, robot_node, start cell.launch.py", kGrey);
  setStatus(status_label_, "Ready", kGrey);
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
  has_result_ = false;
  notice_ = "Starting ...";
  notice_color_ = kGrey;
  run_button_->setEnabled(false);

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
            self->notice_ = "Run refused: another run is going on";
            self->notice_color_ = kRed;
            return;
          }
          self->goal_handle_ = handle;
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
  }
}

void CycleTab::showResult(const GoalHandle::WrappedResult &result) {
  running_ = false;
  goal_handle_.reset();
  has_result_ = true;
  result_code_ = result.code;
  result_ = *result.result;
  notice_.clear();
  if (faults_label_->text().startsWith("Next ")) { // the run used them up
    faults_label_->clear();
  }
}

void CycleTab::toggleEStop(bool pressed) {
  std_msgs::msg::Bool msg;
  msg.data = pressed;
  estop_pub_->publish(msg);
  estop_clicked_.restart();
  styleEStop();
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
        if (response.success) {
          faults_label_->clear();
        } else {
          setStatus(faults_label_,
                    "Reset refused: " +
                        QString::fromStdString(response.message),
                    kRed);
        }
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
                          done ? QString("Next %1 grips fail").arg(count)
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
              if (!self) {
                return;
              }
              if (!done) {
                setStatus(self->faults_label_,
                          "robot_node refused part_present", kRed);
              } else if (present) {
                self->faults_label_->clear();
              } else {
                setStatus(self->faults_label_,
                          "No part present: the cycle waits, then times out",
                          kOrange);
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

  // shown only when something is missing
  connection_label_->setVisible(!cycle_ready || !state.robot_seen);
  if (!cycle_ready || !state.robot_seen) {
    QStringList missing;
    if (!cycle_ready) {
      missing << "cycle_node";
    }
    if (!state.robot_seen) {
      missing << "robot_node";
    }
    connection_label_->setText("Not running: " + missing.join(", ") +
                               ", start cell.launch.py");
    part_present_known_ = false;
  } else {
    fetchPartPresent();
  }

  // a run started anywhere counts, e.g. with ros2 action send_goal
  const bool active = state.run_status == GoalStatus::STATUS_ACCEPTED ||
                      state.run_status == GoalStatus::STATUS_EXECUTING ||
                      state.run_status == GoalStatus::STATUS_CANCELING;
  run_button_->setEnabled(cycle_ready && !running_ && !active);
  cancel_button_->setEnabled(goal_handle_ != nullptr);
  showStatus(state, active);

  parts_table_->setRowCount(static_cast<int>(state.parts.size()));
  for (int row = 0; row < parts_table_->rowCount(); ++row) {
    const auto &[id, part_state] = state.parts[row];
    parts_table_->setItem(row, 0, cell(QString::number(id)));
    parts_table_->setItem(
        row, 1,
        cell(QString::fromStdString(part_state), stateColor(part_state)));
  }

  showRobot(state);

  // newest first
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

void CycleTab::showStatus(const CycleState &state, bool active) {
  const QString seconds = QString::number(state.run_seconds, 'f', 1);
  if (active) {
    notice_.clear();
    if (!running_) { // started elsewhere: the last result here is old
      has_result_ = false;
    }
    QString text = state.run_status == GoalStatus::STATUS_CANCELING
                       ? "Cancelling ..."
                       : "Running " + seconds + " s";
    if (state.part_id > 0) {
      text += QString(": part %1, %2")
                  .arg(state.part_id)
                  .arg(QString::fromStdString(state.step));
    }
    setStatus(status_label_, text, kOrange);
    return;
  }
  if (!notice_.isEmpty()) {
    setStatus(status_label_, notice_, notice_color_);
    return;
  }
  if (!has_result_) {
    if (state.run_status == GoalStatus::STATUS_UNKNOWN) {
      setStatus(status_label_, "Ready", kGrey);
    } else { // a run started elsewhere: only its status is known
      setStatus(status_label_,
                QString("Last run %1 after %2 s")
                    .arg(statusName(state.run_status), seconds),
                state.run_status == GoalStatus::STATUS_SUCCEEDED ? kGreen
                                                                 : kRed);
    }
    return;
  }

  const QString placed =
      state.parts.empty() ? QString("%1 parts placed").arg(result_.parts_placed)
                          : QString("%1 of %2 parts placed")
                                .arg(result_.parts_placed)
                                .arg(state.parts.size());
  switch (result_code_) {
  case rclcpp_action::ResultCode::SUCCEEDED:
    setStatus(status_label_,
              QString("SUCCEEDED after %1 s: %2").arg(seconds, placed), kGreen);
    break;
  case rclcpp_action::ResultCode::CANCELED:
    setStatus(status_label_,
              QString("CANCELED after %1 s: %2").arg(seconds, placed), kOrange);
    break;
  default:
    setStatus(status_label_,
              QString("ABORTED after %1 s: %2, %3")
                  .arg(seconds, reason(result_), placed),
              kRed);
  }
}

void CycleTab::showRobot(const CycleState &state) {
  if (!state.robot_seen) {
    robot_label_->setText("<b>Robot:</b> -");
    reset_button_->setEnabled(false);
    return;
  }
  const auto &tool = state.robot.tool_pose;
  const double yaw =
      2.0 * std::atan2(tool.orientation.y, tool.orientation.x) * 180.0 / M_PI;
  QString gripper = "gripper open";
  if (state.robot.gripper_closed) {
    gripper = state.robot.holds_part ? "holding a part" : "gripper closed";
  }
  robot_label_->setText(QString("<b>Robot:</b> (%1, %2, %3) mm, yaw %4°, %5%6")
                            .arg(tool.position.x * 1000, 0, 'f', 0)
                            .arg(tool.position.y * 1000, 0, 'f', 0)
                            .arg(tool.position.z * 1000, 0, 'f', 0)
                            .arg(yaw, 0, 'f', 0)
                            .arg(gripper)
                            .arg(state.robot.moving ? ", moving" : ""));

  // follow a stop pressed elsewhere, not just clicked here
  if (estop_button_->isChecked() != state.robot.estop_active &&
      (!estop_clicked_.isValid() || estop_clicked_.elapsed() > 1000)) {
    const QSignalBlocker block(estop_button_);
    estop_button_->setChecked(state.robot.estop_active);
    styleEStop();
  }

  // a reset is only needed after the stop was released
  const bool needed = state.robot.reset_required && !state.robot.estop_active;
  reset_button_->setEnabled(needed);
  reset_button_->setText(needed ? "Reset (required)" : "Reset");
  reset_button_->setStyleSheet(
      needed ? "QPushButton { color: white; background-color: #e65100; "
               "font-weight: bold; }"
             : "");
}

} // namespace pickplace_viz
