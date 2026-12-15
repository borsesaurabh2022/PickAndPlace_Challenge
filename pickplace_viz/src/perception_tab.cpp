// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#include "pickplace_viz/perception_tab.hpp"

#include <QDateTime>
#include <QHBoxLayout>
#include <QPointer>
#include <QVBoxLayout>

#include <string>
#include <vector>

#include "pickplace_msgs/msg/error_codes.hpp"
#include "pickplace_viz/error_codes.hpp"
#include "pickplace_viz/service_call.hpp"
#include "pickplace_viz/widgets.hpp"

namespace pickplace_viz {

using DetectParts = pickplace_msgs::srv::DetectParts;
using ErrorCodes = pickplace_msgs::msg::ErrorCodes;

namespace {
constexpr int kAnswerTimeoutMs = 5000;
} // namespace

PerceptionTab::PerceptionTab(QWidget *parent) : QWidget(parent) {
  connection_label_ = new QLabel;
  source_label_ = new QLabel("Source: -");
  method_box_ = new QComboBox;
  method_box_->addItems({"threshold", "edges"});
  detect_button_ = new QPushButton("Detect");
  detect_button_->setEnabled(false);
  result_label_ = new QLabel;
  result_label_->setWordWrap(true);
  parts_table_ = makeTable({"Part", "u (px)", "v (px)", "Angle (deg)"});

  auto *method_row = new QHBoxLayout;
  method_row->addWidget(new QLabel("Method"));
  method_row->addWidget(method_box_, 1);
  method_row->addWidget(detect_button_);

  auto *layout = new QVBoxLayout(this);
  layout->addWidget(connection_label_);
  layout->addWidget(source_label_);
  layout->addLayout(method_row);
  layout->addWidget(result_label_);
  layout->addWidget(parts_table_, 1);
  layout->addWidget(
      hintLabel("The annotated image is shown in the Image display."));

  setStatus(connection_label_, "perception_node: not connected", kGrey);

  connect(detect_button_, &QPushButton::clicked, this, &PerceptionTab::detect);
  connection_timer_ = new QTimer(this);
  connect(connection_timer_, &QTimer::timeout, this,
          &PerceptionTab::checkConnection);
}

void PerceptionTab::setNode(const rclcpp::Node::SharedPtr &node) {
  node_ = node;
  // relative names: RViz started in the cell's namespace finds its nodes
  detect_client_ = node_->create_client<DetectParts>("detect_parts");
  params_client_ =
      std::make_shared<rclcpp::AsyncParametersClient>(node_, "perception_node");
  connection_timer_->start(1000);
  checkConnection();
}

void PerceptionTab::checkConnection() {
  const bool connected = detect_client_->service_is_ready();
  if (connected && !source_known_) {
    fetchSource();
  }
  if (connected == connected_) {
    return;
  }
  connected_ = connected;
  detect_button_->setEnabled(connected_ && !waiting_);
  if (connected_) {
    setStatus(connection_label_, "perception_node: connected", kGreen);
  } else {
    setStatus(connection_label_,
              "perception_node: not running, start perception.launch.py",
              kGrey);
    source_label_->setText("Source: -");
    source_known_ = false;
  }
}

void PerceptionTab::fetchSource() {
  if (!params_client_->service_is_ready()) {
    return; // asked again on the next check
  }
  source_known_ = true;
  QPointer<PerceptionTab> self(this);
  params_client_->get_parameters(
      {"source", "source_name", "method"},
      [self](std::shared_future<std::vector<rclcpp::Parameter>> future) {
        const auto params = future.get();
        if (!self || params.size() != 3) {
          return;
        }
        const auto source = QString::fromStdString(params[0].as_string());
        const auto name = QString::fromStdString(params[1].as_string());
        const auto method = QString::fromStdString(params[2].as_string());
        QMetaObject::invokeMethod(
            self,
            [self, source, name, method] {
              if (!self) {
                return;
              }
              self->source_label_->setText(
                  QString("Source: %1 %2").arg(source, name));
              self->method_box_->setCurrentText(method);
            },
            Qt::QueuedConnection);
      });
}

void PerceptionTab::detect() {
  auto request = std::make_shared<DetectParts::Request>();
  request->method = method_box_->currentText().toStdString();
  waiting_ = true;
  detect_button_->setEnabled(false);
  parts_table_->setRowCount(0);
  setStatus(result_label_,
            QString("Detecting with %1 ...").arg(method_box_->currentText()),
            kGrey);

  callService<DetectParts>(
      this, detect_client_, request, kAnswerTimeoutMs,
      [this](const DetectParts::Response &response) { showResult(response); },
      [this] {
        waiting_ = false;
        detect_button_->setEnabled(connected_);
        setStatus(result_label_, "No answer from detect_parts within 5 s",
                  kRed);
      });
}

void PerceptionTab::showResult(const DetectParts::Response &response) {
  waiting_ = false;
  detect_button_->setEnabled(connected_);
  if (response.error_code != ErrorCodes::NONE) {
    setStatus(result_label_, errorText(response.error_code, response.message),
              kRed);
    return;
  }

  const auto stamp = QDateTime::fromMSecsSinceEpoch(
      static_cast<qint64>(response.header.stamp.sec) * 1000 +
      response.header.stamp.nanosec / 1000000);
  setStatus(result_label_,
            QString("%1 in the %2 x %3 px image of %4")
                .arg(QString::fromStdString(response.message))
                .arg(response.image_width)
                .arg(response.image_height)
                .arg(stamp.toString("HH:mm:ss.zzz")),
            kGreen);

  parts_table_->setRowCount(static_cast<int>(response.parts.size()));
  for (int row = 0; row < parts_table_->rowCount(); ++row) {
    const auto &part = response.parts[row];
    parts_table_->setItem(row, 0, cell(QString::number(part.part_id)));
    parts_table_->setItem(row, 1, cell(QString::number(part.u, 'f', 1)));
    parts_table_->setItem(row, 2, cell(QString::number(part.v, 'f', 1)));
    parts_table_->setItem(row, 3,
                          cell(QString::number(part.angle_deg, 'f', 1)));
  }
}

} // namespace pickplace_viz
