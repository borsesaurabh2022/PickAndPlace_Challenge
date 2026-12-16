// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#include "pickplace_viz/calibration_tab.hpp"

#include <QGroupBox>
#include <QHBoxLayout>
#include <QPointer>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

#include "pickplace_msgs/msg/error_codes.hpp"
#include "pickplace_viz/error_codes.hpp"
#include "pickplace_viz/service_call.hpp"
#include "pickplace_viz/widgets.hpp"

namespace pickplace_viz {

using ErrorCodes = pickplace_msgs::msg::ErrorCodes;
using GetPickTargets = pickplace_msgs::srv::GetPickTargets;
using PixelToRobot = pickplace_msgs::srv::PixelToRobot;

namespace {

constexpr int kConvertTimeoutMs = 3000;
constexpr int kTargetsTimeoutMs = 8000; // calibration waits up to 5 s
constexpr double kMaxCheckErrorMm = 1.0;

double toolYawDeg(const geometry_msgs::msg::Quaternion &q) {
  return 2.0 * std::atan2(q.y, q.x) * 180.0 / M_PI;
}

QString mm(double metres) { return QString::number(metres * 1000, 'f', 1); }

QDoubleSpinBox *spinBox(double min, double max, double value) {
  auto *box = new QDoubleSpinBox;
  box->setRange(min, max);
  box->setDecimals(1);
  box->setValue(value);
  return box;
}

} // namespace

struct CalibrationTab::Check {
  QSizeF resolution;
  QPolygonF pixel_points; // px of the calibrated image
  QPolygonF robot_points; // m
  QPolygonF converted;    // m: the calibration points, then the image corners
  int missing = 0;
  bool failed = false;
  std::string base_frame;
};

CalibrationTab::CalibrationTab(QWidget *parent) : QWidget(parent) {
  connection_label_ = new QLabel;

  // the fit, checked on the calibration points themselves
  check_label_ = new QLabel("-");
  check_label_->setWordWrap(true);
  check_table_ =
      makeTable({"Point (px)", "Expected (mm)", "Result (mm)", "Error (mm)"});
  check_table_->setMaximumHeight(150);
  auto *check_box = new QGroupBox("Calibration check");
  auto *check_layout = new QVBoxLayout(check_box);
  check_layout->addWidget(check_label_);
  check_layout->addWidget(check_table_);

  // one pixel of the calibrated camera image to a pick pose
  u_box_ = spinBox(0, 640, 320);
  v_box_ = spinBox(0, 480, 240);
  angle_box_ = spinBox(-90, 90, 0);
  convert_button_ = new QPushButton("Convert");
  convert_button_->setEnabled(false);
  convert_label_ = new QLabel;
  convert_label_->setWordWrap(true);
  auto *convert_row = new QHBoxLayout;
  convert_row->addWidget(new QLabel("u"));
  convert_row->addWidget(u_box_);
  convert_row->addWidget(new QLabel("v"));
  convert_row->addWidget(v_box_);
  convert_row->addWidget(new QLabel("angle"));
  convert_row->addWidget(angle_box_);
  convert_row->addWidget(convert_button_);
  auto *convert_box = new QGroupBox("Convert a pixel (calibrated image)");
  auto *convert_layout = new QVBoxLayout(convert_box);
  convert_layout->addLayout(convert_row);
  convert_layout->addWidget(convert_label_);

  // the parts the camera sees, as the robot picks them
  method_box_ = new QComboBox;
  method_box_->addItems({"threshold", "edges"});
  targets_button_ = new QPushButton("Get pick targets");
  targets_button_->setEnabled(false);
  targets_label_ = new QLabel;
  targets_label_->setWordWrap(true);
  targets_table_ = makeTable(
      {"Part", "u (px)", "v (px)", "x (mm)", "y (mm)", "Yaw (°)", "Area"});
  auto *method_row = new QHBoxLayout;
  method_row->addWidget(new QLabel("Method"));
  method_row->addWidget(method_box_, 1);
  method_row->addWidget(targets_button_);
  auto *targets_box = new QGroupBox("Pick targets");
  auto *targets_layout = new QVBoxLayout(targets_box);
  targets_layout->addLayout(method_row);
  targets_layout->addWidget(targets_label_);
  targets_layout->addWidget(targets_table_, 1);

  auto *layout = new QVBoxLayout(this);
  layout->addWidget(connection_label_);
  layout->addWidget(check_box);
  layout->addWidget(convert_box);
  layout->addWidget(targets_box, 1);
  layout->addWidget(
      hintLabel(QString(kTableLegend) +
                "<br>&bull; <b>pick_ / approach_&lt;id&gt;</b>: tool poses "
                "per part"));

  setStatus(connection_label_, "calibration_node: not connected", kGrey);

  connect(convert_button_, &QPushButton::clicked, this,
          &CalibrationTab::convert);
  connect(targets_button_, &QPushButton::clicked, this,
          &CalibrationTab::getPickTargets);
  connection_timer_ = new QTimer(this);
  connect(connection_timer_, &QTimer::timeout, this,
          &CalibrationTab::checkConnection);
}

void CalibrationTab::setNode(const rclcpp::Node::SharedPtr &node) {
  node_ = node;
  // relative names: RViz started in the cell's namespace finds its nodes
  pixel_client_ = node_->create_client<PixelToRobot>("pixel_to_robot");
  targets_client_ = node_->create_client<GetPickTargets>("get_pick_targets");
  params_client_ = std::make_shared<rclcpp::AsyncParametersClient>(
      node_, "calibration_node");
  pose_view_ = std::make_unique<PoseView>(node_);
  connection_timer_->start(1000);
  checkConnection();
}

void CalibrationTab::checkConnection() {
  const bool connected = pixel_client_->service_is_ready();
  if (connected && !calibration_known_) {
    fetchCalibration();
  }
  if (connected == connected_) {
    return;
  }
  connected_ = connected;
  convert_button_->setEnabled(connected_ && !converting_);
  targets_button_->setEnabled(connected_ && !getting_targets_);
  if (connected_) {
    setStatus(connection_label_,
              "calibration_node: connected (pick targets also need the "
              "perception)",
              kGreen);
  } else {
    setStatus(connection_label_,
              "calibration_node: not running, start calibration.launch.py",
              kGrey);
    calibration_known_ = false;
  }
}

void CalibrationTab::fetchCalibration() {
  if (!params_client_->service_is_ready()) {
    return; // asked again on the next check
  }
  calibration_known_ = true;
  QPointer<CalibrationTab> self(this);
  params_client_->get_parameters(
      {"resolution", "pixel_points", "robot_points_mm", "base_frame"},
      [self](std::shared_future<std::vector<rclcpp::Parameter>> future) {
        const auto params = future.get();
        if (!self || params.size() != 4) {
          return;
        }
        const auto resolution = params[0].as_integer_array();
        const auto pixel = params[1].as_double_array();
        const auto robot = params[2].as_double_array();
        if (resolution.size() != 2 || pixel.size() != robot.size() ||
            pixel.size() % 2 != 0) {
          return;
        }
        auto check = std::make_shared<Check>();
        check->resolution = QSizeF(resolution[0], resolution[1]);
        for (size_t i = 0; i < pixel.size(); i += 2) {
          check->pixel_points << QPointF(pixel[i], pixel[i + 1]);
          check->robot_points << QPointF(robot[i] / 1000, robot[i + 1] / 1000);
        }
        check->base_frame = params[3].as_string();
        QMetaObject::invokeMethod(
            self,
            [self, check] {
              if (self) {
                self->checkPoints(check);
              }
            },
            Qt::QueuedConnection);
      });
}

void CalibrationTab::checkPoints(const std::shared_ptr<Check> &check) {
  // the calibration points, then the corners of the camera image
  const double width = check->resolution.width();
  const double height = check->resolution.height();
  QPolygonF pixels = check->pixel_points;
  pixels << QPointF(0, 0) << QPointF(width, 0) << QPointF(width, height)
         << QPointF(0, height);
  check->converted = QPolygonF(pixels.size());
  check->missing = pixels.size();
  u_box_->setMaximum(width);
  v_box_->setMaximum(height);
  setStatus(check_label_, "Converting the calibration points ...", kGrey);

  for (int i = 0; i < pixels.size(); ++i) {
    auto request = std::make_shared<PixelToRobot::Request>();
    request->u = pixels[i].x();
    request->v = pixels[i].y();
    callService<PixelToRobot>(
        this, pixel_client_, request, kConvertTimeoutMs,
        [this, check, i](const PixelToRobot::Response &response) {
          check->converted[i] =
              QPointF(response.pick.position.x, response.pick.position.y);
          if (--check->missing == 0) {
            showCheck(*check);
          }
        },
        [this, check] {
          if (!check->failed) {
            check->failed = true;
            calibration_known_ = false; // tried again on the next check
            setStatus(check_label_, "No answer from pixel_to_robot", kRed);
          }
        });
  }
}

void CalibrationTab::showCheck(const Check &check) {
  const int points = check.pixel_points.size();
  double worst_mm = 0.0;
  check_table_->setRowCount(points);
  for (int row = 0; row < points; ++row) {
    const auto &pixel = check.pixel_points[row];
    const auto &expected = check.robot_points[row];
    const auto &converted = check.converted[row];
    const double error_mm =
        std::hypot(converted.x() - expected.x(), converted.y() - expected.y()) *
        1000;
    worst_mm = std::max(worst_mm, error_mm);
    check_table_->setItem(
        row, 0,
        cell(
            QString("P%1: %2, %3").arg(row + 1).arg(pixel.x()).arg(pixel.y())));
    check_table_->setItem(
        row, 1,
        cell(QString("%1, %2").arg(mm(expected.x()), mm(expected.y()))));
    check_table_->setItem(
        row, 2,
        cell(QString("%1, %2").arg(mm(converted.x()), mm(converted.y()))));
    check_table_->setItem(row, 3,
                          cell(QString::number(error_mm, 'f', 2),
                               error_mm < kMaxCheckErrorMm ? kGreen : kOrange));
  }
  check_table_->resizeRowsToContents();
  if (worst_mm < kMaxCheckErrorMm) {
    setStatus(check_label_,
              QString("The fit maps the %1 calibration points within %2 mm")
                  .arg(points)
                  .arg(worst_mm, 0, 'f', 2),
              kGreen);
  } else {
    setStatus(check_label_,
              QString("Calibration points off by up to %1 mm: check the points")
                  .arg(worst_mm, 0, 'f', 1),
              kOrange);
  }
  pose_view_->setCalibration(check.resolution, check.pixel_points,
                             check.robot_points, check.converted.mid(points),
                             check.base_frame);
}

void CalibrationTab::convert() {
  auto request = std::make_shared<PixelToRobot::Request>();
  request->u = u_box_->value();
  request->v = v_box_->value();
  request->angle_deg = angle_box_->value();
  converting_ = true;
  convert_button_->setEnabled(false);
  callService<PixelToRobot>(
      this, pixel_client_, request, kConvertTimeoutMs,
      [this](const PixelToRobot::Response &response) {
        showConversion(response);
      },
      [this] {
        converting_ = false;
        convert_button_->setEnabled(connected_);
        setStatus(convert_label_, "No answer from pixel_to_robot within 3 s",
                  kRed);
      });
}

void CalibrationTab::showConversion(const PixelToRobot::Response &response) {
  converting_ = false;
  convert_button_->setEnabled(connected_);
  if (response.error_code != ErrorCodes::NONE) {
    setStatus(convert_label_, errorText(response.error_code, response.message),
              kRed);
    return;
  }
  const auto &pick = response.pick.position;
  const QString pose =
      QString("Pick x %1, y %2, z %3 mm, yaw %4°\nApproach z %5 mm, ")
          .arg(mm(pick.x), mm(pick.y), mm(pick.z))
          .arg(toolYawDeg(response.pick.orientation), 0, 'f', 1)
          .arg(mm(response.approach.position.z));
  if (response.in_calibrated_area) {
    setStatus(convert_label_, pose + "inside the calibrated area", kGreen);
  } else {
    setStatus(convert_label_,
              pose + "outside the calibrated area: extrapolated", kOrange);
  }
}

void CalibrationTab::getPickTargets() {
  auto request = std::make_shared<GetPickTargets::Request>();
  request->method = method_box_->currentText().toStdString();
  getting_targets_ = true;
  targets_button_->setEnabled(false);
  targets_table_->setRowCount(0);
  setStatus(targets_label_,
            QString("Getting pick targets with %1 ...")
                .arg(method_box_->currentText()),
            kGrey);
  callService<GetPickTargets>(
      this, targets_client_, request, kTargetsTimeoutMs,
      [this](const GetPickTargets::Response &response) {
        showTargets(response);
      },
      [this] {
        getting_targets_ = false;
        targets_button_->setEnabled(connected_);
        setStatus(targets_label_, "No answer from get_pick_targets within 8 s",
                  kRed);
      });
}

void CalibrationTab::showTargets(const GetPickTargets::Response &response) {
  getting_targets_ = false;
  targets_button_->setEnabled(connected_);
  // the views follow by themselves: calibration also publishes on pick_targets
  if (response.error_code != ErrorCodes::NONE) {
    setStatus(targets_label_, errorText(response.error_code, response.message),
              kRed);
    return;
  }

  const bool all_inside =
      std::all_of(response.targets.begin(), response.targets.end(),
                  [](const auto &target) { return target.in_calibrated_area; });
  QString text = QString::fromStdString(response.message);
  if (!response.targets.empty()) {
    const auto &first = response.targets.front();
    text += QString("; pick z %1 mm, approach z %2 mm")
                .arg(mm(first.pick.position.z), mm(first.approach.position.z));
  }
  setStatus(targets_label_, text, all_inside ? kGreen : kOrange);

  targets_table_->setRowCount(static_cast<int>(response.targets.size()));
  for (int row = 0; row < targets_table_->rowCount(); ++row) {
    const auto &target = response.targets[row];
    const auto &part = target.detection;
    const auto &pick = target.pick.position;
    targets_table_->setItem(row, 0, cell(QString::number(part.part_id)));
    targets_table_->setItem(row, 1, cell(QString::number(part.u, 'f', 1)));
    targets_table_->setItem(row, 2, cell(QString::number(part.v, 'f', 1)));
    targets_table_->setItem(row, 3, cell(mm(pick.x)));
    targets_table_->setItem(row, 4, cell(mm(pick.y)));
    targets_table_->setItem(
        row, 5,
        cell(QString::number(toolYawDeg(target.pick.orientation), 'f', 1)));
    targets_table_->setItem(row, 6,
                            target.in_calibrated_area ? cell("in", kGreen)
                                                      : cell("out", kOrange));
  }
}

} // namespace pickplace_viz
