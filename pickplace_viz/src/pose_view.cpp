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

namespace pickplace_viz {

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
      [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {
        image_ = msg;
        if (image_pending_) { // targets came before the first image
          image_pending_ = false;
          publishImage();
        }
      });
  // calibration's last result, whoever asked: the panel or the cycle
  targets_sub_ = node_->create_subscription<pickplace_msgs::msg::PickTargets>(
      "pick_targets", latched,
      [this](pickplace_msgs::msg::PickTargets::ConstSharedPtr msg) {
        targets_ = *msg;
        if (!msg->header.frame_id.empty()) {
          base_frame_ = msg->header.frame_id;
        }
        publishImage();
        publishMarkers();
        publishTransforms();
      });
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

void PoseView::publishImage() {
  if (!image_) {
    image_pending_ = true; // drawn when the first camera image comes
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
    painter.setBrush(kArea);
    QPointF centre;
    for (const auto &p : area) {
      centre += p / area.size();
    }
    for (int i = 0; i < area.size(); ++i) { // the calibration points P1-P4
      painter.drawEllipse(area[i], 3.5 * unit, 3.5 * unit);
      const QPointF out = area[i] - centre;
      const QPointF at =
          area[i] + out * (14 * unit / std::hypot(out.x(), out.y()));
      painter.drawText(QRectF(at - QPointF(15 * unit, 8 * unit),
                              QSizeF(30 * unit, 16 * unit)),
                       Qt::AlignCenter, QString("P%1").arg(i + 1));
    }
    painter.setBrush(Qt::NoBrush);
    painter.drawText(area.first() + QPointF(4 * unit, -6 * unit),
                     "calibrated area (between the 4 calibration points)");
  }

  int outside = 0;
  for (const auto &target : targets_.targets) {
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
  QColor status_color;
  if (targets_.targets.empty()) {
    status = "no pick targets"; // the last request failed
    status_color = QColor(229, 57, 53);
  } else {
    const auto &first = targets_.targets.front();
    info += QString("%1 pick targets, pick z %2 mm, approach z %3 mm  |  ")
                .arg(targets_.targets.size())
                .arg(first.pick.position.z * 1000, 0, 'f', 1)
                .arg(first.approach.position.z * 1000, 0, 'f', 1);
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

  auto make = [&](const std::string &ns, int id, int type, const QColor &color,
                  double alpha = 1.0) {
    Marker marker;
    marker.header.frame_id = base_frame_;
    marker.ns = ns;
    marker.id = id;
    marker.type = type;
    marker.action = Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = marker.scale.y = marker.scale.z = 1.0;
    marker.color = rgba(color, alpha);
    return marker;
  };
  auto label = [&](const std::string &ns, int id, const QPointF &at,
                   const QString &text, const QColor &color, double size) {
    auto marker = make(ns, id, Marker::TEXT_VIEW_FACING, color);
    marker.pose.position = point(at.x(), at.y(), 0.01);
    marker.scale.z = size;
    marker.text = text.toStdString();
    markers.markers.push_back(marker);
  };
  // a label just outside the middle of edge i of a rectangle
  auto beside = [](const QPolygonF &corners, int i, double distance) {
    QPointF centre;
    for (const auto &p : corners) {
      centre += p / corners.size();
    }
    const QPointF middle = (corners[i] + corners[(i + 1) % corners.size()]) / 2;
    const QPointF out = middle - centre;
    return middle + out * (distance / std::hypot(out.x(), out.y()));
  };

  // what the whole camera image covers: solid
  if (camera_field_.size() == 4) {
    auto line = make("camera_field", 0, Marker::LINE_STRIP, kCamera);
    line.scale.x = 0.002;
    for (const auto &p : camera_field_) {
      line.points.push_back(point(p.x(), p.y(), 0.001));
    }
    line.points.push_back(line.points.front());
    markers.markers.push_back(line);
    // RViz draws spaces in text markers far too wide: single words only,
    // the panel explains them
    label("camera_field", 1, beside(camera_field_, 0, 0.02), "camera_view",
          kCamera, 0.014);
  }

  // the calibrated area: dashed and filled, as on the poses image
  if (robot_area_.size() == 4) {
    auto dashes = make("calibrated_area", 0, Marker::LINE_LIST, kArea);
    dashes.scale.x = 0.002;
    for (int i = 0; i < 4; ++i) {
      const QPointF a = robot_area_[i], b = robot_area_[(i + 1) % 4];
      const double length = std::hypot(b.x() - a.x(), b.y() - a.y());
      for (double s = 0.0; s < length; s += 0.016) { // 10 mm dash, 6 mm gap
        const QPointF from = a + (b - a) * (s / length);
        const QPointF to = a + (b - a) * (std::min(s + 0.010, length) / length);
        dashes.points.push_back(point(from.x(), from.y(), 0.001));
        dashes.points.push_back(point(to.x(), to.y(), 0.001));
      }
    }
    markers.markers.push_back(dashes);
    auto fill = make("calibrated_area", 1, Marker::TRIANGLE_LIST, kArea, 0.12);
    for (int corner : {0, 1, 2, 0, 2, 3}) {
      fill.points.push_back(
          point(robot_area_[corner].x(), robot_area_[corner].y(), 0.0005));
    }
    markers.markers.push_back(fill);
    label("calibrated_area", 2, beside(robot_area_, 2, 0.02), "calibrated_area",
          kArea, 0.014);

    // the calibration points P1-P4, as in the panel's calibration check
    auto dots = make("calibration_points", 0, Marker::SPHERE_LIST, kArea);
    dots.scale.x = dots.scale.y = dots.scale.z = 0.008;
    for (int i = 0; i < 4; ++i) {
      const auto &p = robot_area_[i];
      dots.points.push_back(point(p.x(), p.y(), 0.004));
      QPointF out = p;
      for (const auto &q : robot_area_) {
        out -= q / 4; // from the centre to the point
      }
      const QPointF at = p + out * (0.015 / std::hypot(out.x(), out.y()));
      label("calibration_points", i + 1, at, QString("P%1").arg(i + 1), kArea,
            0.012);
    }
    markers.markers.push_back(dots);
  }
  marker_pub_->publish(markers); // the parts and their poses are TF frames
}

void PoseView::publishTransforms() {
  if (targets_.targets.empty()) {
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
  // the poses of the calibration as they are, tool pointing down; the parts
  // themselves, object_<id>, come from the cycle view as they can move
  for (const auto &target : targets_.targets) {
    const auto id = std::to_string(target.detection.part_id);
    add("pick_" + id, target.pick);
    add("approach_" + id, target.approach);
  }
  tf_broadcaster_->sendTransform(transforms);
}

} // namespace pickplace_viz
