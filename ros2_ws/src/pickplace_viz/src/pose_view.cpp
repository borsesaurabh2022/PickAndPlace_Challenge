// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#include "pickplace_viz/pose_view.hpp"

#include <QFontMetricsF>
#include <QImage>
#include <QPainter>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "pickplace_msgs/msg/error_codes.hpp"
#include "pickplace_viz/error_codes.hpp"

namespace pickplace_viz {

using ErrorCodes = pickplace_msgs::msg::ErrorCodes;
using visualization_msgs::msg::Marker;

namespace {

constexpr int kMaxImageWidth = 1024; // as the annotated image

const QColor kInside(46, 160, 67);
const QColor kOutside(239, 108, 0);
const QColor kArea(0, 188, 212);
const QColor kCamera(66, 133, 244);

/**
 * @brief Yaw of a tool-down pose, whose quaternion is (cos yaw/2, sin yaw/2,
 * 0, 0)
 */
double toolYaw(const geometry_msgs::msg::Quaternion &q) {
  return 2.0 * std::atan2(q.y, q.x);
}

double degrees(double radians) { return radians * 180.0 / M_PI; }

QImage toQImage(const sensor_msgs::msg::Image &msg) {
  QImage::Format format;
  if (msg.encoding == "bgr8") {
    format = QImage::Format_BGR888;
  } else if (msg.encoding == "rgb8") {
    format = QImage::Format_RGB888;
  } else if (msg.encoding == "mono8") {
    format = QImage::Format_Grayscale8;
  } else {
    return QImage();
  }
  const QImage view(msg.data.data(), static_cast<int>(msg.width),
                    static_cast<int>(msg.height), static_cast<int>(msg.step),
                    format);
  return view.convertToFormat(QImage::Format_RGB888); // a copy
}

sensor_msgs::msg::Image toMsg(const QImage &drawn,
                              const std_msgs::msg::Header &header) {
  // smooth scaling and painting may leave 4 bytes per pixel
  const QImage image = drawn.convertToFormat(QImage::Format_RGB888);
  sensor_msgs::msg::Image msg;
  msg.header = header;
  msg.width = image.width();
  msg.height = image.height();
  msg.encoding = "rgb8";
  msg.step = 3 * msg.width;
  msg.data.resize(msg.step * msg.height);
  for (int row = 0; row < image.height(); ++row) { // QImage pads its rows
    std::memcpy(&msg.data[row * msg.step], image.constScanLine(row), msg.step);
  }
  return msg;
}

std_msgs::msg::ColorRGBA rgba(const QColor &color, double alpha = 1.0) {
  std_msgs::msg::ColorRGBA msg;
  msg.r = color.redF();
  msg.g = color.greenF();
  msg.b = color.blueF();
  msg.a = alpha;
  return msg;
}

geometry_msgs::msg::Point point(double x, double y, double z) {
  geometry_msgs::msg::Point msg;
  msg.x = x;
  msg.y = y;
  msg.z = z;
  return msg;
}

} // namespace

PoseView::PoseView(const rclcpp::Node::SharedPtr &node) : node_(node) {
  // latched as the camera image: a display added later still gets the view
  const auto latched = rclcpp::QoS(1).reliable().transient_local();
  image_sub_ = node_->create_subscription<sensor_msgs::msg::Image>(
      "image_raw", latched,
      [this](sensor_msgs::msg::Image::ConstSharedPtr msg) { image_ = msg; });
  image_pub_ =
      node_->create_publisher<sensor_msgs::msg::Image>("pose_image", latched);
  marker_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>(
      "pick_markers", latched);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*node_);
  tf_timer_ = node_->create_wall_timer(std::chrono::milliseconds(100),
                                       [this] { publishTransforms(); });
}

void PoseView::setCalibration(const QSizeF &resolution,
                              const QPolygonF &pixel_area,
                              const QPolygonF &robot_area,
                              const QPolygonF &camera_field,
                              const std::string &base_frame) {
  resolution_ = resolution;
  pixel_area_ = pixel_area;
  robot_area_ = robot_area;
  camera_field_ = camera_field;
  base_frame_ = base_frame;
  publishMarkers();
}

void PoseView::showTargets(
    const pickplace_msgs::srv::GetPickTargets::Response &response) {
  response_ = response;
  publishImage();
  publishMarkers();
  publishTransforms();
}

void PoseView::publishImage() {
  if (!image_) {
    RCLCPP_WARN(node_->get_logger(),
                "pose_image: no camera image on image_raw yet");
    return;
  }
  QImage image = toQImage(*image_);
  if (image.isNull()) {
    RCLCPP_WARN(node_->get_logger(), "pose_image: unsupported encoding %s",
                image_->encoding.c_str());
    return;
  }
  const double scale = std::min(1.0, double(kMaxImageWidth) / image.width());
  if (scale < 1.0) {
    image = image.scaledToWidth(kMaxImageWidth, Qt::SmoothTransformation);
  }
  const double unit = image.width() / 640.0; // lines and text grow with it

  QPainter painter(&image);
  painter.setRenderHint(QPainter::Antialiasing);
  QFont font = painter.font();
  font.setPixelSize(std::max(10, int(11 * unit)));
  font.setBold(true);
  painter.setFont(font);
  const QFontMetricsF metrics(font);

  // calibrated area: the calibration points, from the calibrated image size
  if (pixel_area_.size() > 2 && resolution_.width() > 0) {
    QPolygonF area;
    for (const auto &p : pixel_area_) {
      area << QPointF(p.x() * image.width() / resolution_.width(),
                      p.y() * image.height() / resolution_.height());
    }
    painter.setPen(QPen(kArea, 1.5 * unit, Qt::DashLine));
    painter.drawPolygon(area);
    painter.drawText(area.first() + QPointF(4 * unit, -6 * unit),
                     "calibrated area");
  }

  int outside = 0;
  for (const auto &target : response_.targets) {
    const auto &part = target.detection;
    const QColor color = target.in_calibrated_area ? kInside : kOutside;
    outside += target.in_calibrated_area ? 0 : 1;

    // centre and long side; the angle is clockwise on screen, v points down
    const QPointF centre(part.u * scale, part.v * scale);
    const double angle = part.angle_deg * M_PI / 180.0;
    const QPointF axis(28 * unit * std::cos(angle),
                       28 * unit * std::sin(angle));
    painter.setPen(QPen(color, 2.5 * unit));
    painter.drawLine(centre - axis, centre + axis);
    painter.setBrush(color);
    painter.drawEllipse(centre, 4 * unit, 4 * unit);
    painter.setBrush(Qt::NoBrush);

    const auto &position = target.pick.position;
    const QString text =
        QString("%1: x %2  y %3 mm\nyaw %4 deg")
            .arg(part.part_id)
            .arg(position.x * 1000, 0, 'f', 1)
            .arg(position.y * 1000, 0, 'f', 1)
            .arg(degrees(toolYaw(target.pick.orientation)), 0, 'f', 1);
    const QSizeF size(metrics.horizontalAdvance(text.section('\n', 0, 0)) +
                          10 * unit,
                      2 * metrics.height() + 6 * unit);
    QRectF box(centre + QPointF(-size.width() / 2, 34 * unit), size);
    box.moveLeft(std::clamp(box.left(), 0.0, image.width() - box.width()));
    box.moveTop(std::min(box.top(), image.height() - 24 * unit - box.height()));
    painter.fillRect(box, QColor(0, 0, 0, 180));
    painter.setPen(QPen(color, 1.5 * unit));
    painter.drawRect(box);
    painter.setPen(Qt::white);
    painter.drawText(box.adjusted(5 * unit, 3 * unit, 0, 0),
                     Qt::AlignLeft | Qt::AlignTop, text);
  }

  // info bar, as the annotated image has one
  const QRectF bar(0, image.height() - 22 * unit, image.width(), 22 * unit);
  painter.fillRect(bar, Qt::black);
  QString info = "Calibration  |  ";
  QString status;
  QColor status_color = kInside;
  if (response_.error_code != ErrorCodes::NONE) {
    status = errorText(response_.error_code, response_.message);
    status_color = QColor(229, 57, 53);
  } else {
    if (!response_.targets.empty()) {
      const auto &first = response_.targets.front();
      info += QString("%1 pick targets, pick z %2 mm, approach z %3 mm  |  ")
                  .arg(response_.targets.size())
                  .arg(first.pick.position.z * 1000, 0, 'f', 1)
                  .arg(first.approach.position.z * 1000, 0, 'f', 1);
    }
    status = outside ? QString("%1 outside the calibrated area").arg(outside)
                     : QString("all inside the calibrated area");
    status_color = outside ? kOutside : kInside;
  }
  const QRectF text_area = bar.adjusted(8 * unit, 0, 0, 0);
  painter.setPen(Qt::white);
  painter.drawText(text_area, Qt::AlignLeft | Qt::AlignVCenter, info);
  painter.setPen(status_color);
  painter.drawText(text_area.adjusted(metrics.horizontalAdvance(info), 0, 0, 0),
                   Qt::AlignLeft | Qt::AlignVCenter, status);
  painter.end();

  image_pub_->publish(toMsg(image, image_->header));
}

void PoseView::publishMarkers() {
  visualization_msgs::msg::MarkerArray markers;
  Marker clear;
  clear.action = Marker::DELETEALL;
  markers.markers.push_back(clear);

  auto add = [&](const std::string &ns, int id, int type) -> Marker & {
    Marker marker;
    marker.header.frame_id = base_frame_;
    marker.ns = ns;
    marker.id = id;
    marker.type = type;
    marker.action = Marker::ADD;
    marker.pose.orientation.w = 1.0;
    markers.markers.push_back(marker);
    return markers.markers.back();
  };
  auto outline = [&](const std::string &ns, const QPolygonF &corners,
                     const QColor &color, const std::string &label) {
    if (corners.size() < 3) {
      return;
    }
    auto &line = add(ns, 0, Marker::LINE_STRIP);
    line.scale.x = 0.002;
    line.color = rgba(color);
    for (const auto &p : corners) {
      line.points.push_back(point(p.x(), p.y(), 0.001));
    }
    line.points.push_back(line.points.front());
    auto &text = add(ns, 1, Marker::TEXT_VIEW_FACING);
    text.pose.position = point(corners.first().x(), corners.first().y(), 0.01);
    text.scale.z = 0.012;
    text.color = rgba(color);
    text.text = label;
  };
  outline("camera_field", camera_field_, kCamera, "camera view");
  outline("calibrated_area", robot_area_, kArea, "calibrated area");
  marker_pub_->publish(markers); // the parts and their poses are TF frames
}

void PoseView::publishTransforms() {
  if (response_.targets.empty()) {
    return;
  }
  const auto stamp = node_->now();
  std::vector<geometry_msgs::msg::TransformStamped> transforms;
  auto add = [&](const std::string &name,
                 const geometry_msgs::msg::Pose &pose) {
    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = stamp;
    transform.header.frame_id = base_frame_;
    transform.child_frame_id = name;
    transform.transform.translation.x = pose.position.x;
    transform.transform.translation.y = pose.position.y;
    transform.transform.translation.z = pose.position.z;
    transform.transform.rotation = pose.orientation;
    transforms.push_back(transform);
  };
  for (const auto &target : response_.targets) {
    const auto id = std::to_string(target.detection.part_id);

    // the part on the table: z up as base_link, x along its long side
    const double yaw = toolYaw(target.pick.orientation);
    geometry_msgs::msg::Pose object;
    object.position.x = target.pick.position.x;
    object.position.y = target.pick.position.y;
    object.orientation.z = std::sin(yaw / 2);
    object.orientation.w = std::cos(yaw / 2);
    add("object_" + id, object);

    // the poses of the calibration as they are: tool pointing down
    add("pick_" + id, target.pick);
    add("approach_" + id, target.approach);
  }
  tf_broadcaster_->sendTransform(transforms);
}

} // namespace pickplace_viz
