// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#ifndef PICKPLACE_VIZ__POSE_VIEW_HPP_
#define PICKPLACE_VIZ__POSE_VIEW_HPP_

#include <QPolygonF>
#include <QSizeF>

#include <memory>
#include <string>

#include "pickplace_msgs/srv/get_pick_targets.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace pickplace_viz {

/**
 * @brief Shows pick targets in RViz: the camera image with the robot pose of
 * each part (pose_image), per part the frames object_<id>, pick_<id> and
 * approach_<id> (TF), and the calibration outlines on the table (pick_markers)
 */
class PoseView {
public:
  /**
   * @brief A constructor for pickplace_viz::PoseView
   * @param node Node for the topics, spun by the caller
   */
  explicit PoseView(const rclcpp::Node::SharedPtr &node);

  /**
   * @brief Outline the calibration on the image and on the table
   * @param resolution Size of the calibrated camera image (px)
   * @param pixel_area Calibration points in that image (px)
   * @param robot_area The same points on the table (m)
   * @param camera_field Corners of the camera image on the table (m)
   * @param base_frame Robot base frame of the poses
   */
  void setCalibration(const QSizeF &resolution, const QPolygonF &pixel_area,
                      const QPolygonF &robot_area,
                      const QPolygonF &camera_field,
                      const std::string &base_frame);

  /**
   * @brief Show the targets of this answer, drawn on the latest camera image;
   * an answer with an error clears the view and names the error
   */
  void
  showTargets(const pickplace_msgs::srv::GetPickTargets::Response &response);

private:
  void publishImage();
  void publishMarkers();
  void publishTransforms();

  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
      marker_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr tf_timer_;

  sensor_msgs::msg::Image::ConstSharedPtr image_;
  pickplace_msgs::srv::GetPickTargets::Response response_;
  QSizeF resolution_;
  QPolygonF pixel_area_;
  QPolygonF robot_area_;
  QPolygonF camera_field_;
  std::string base_frame_ = "base_link";
};

} // namespace pickplace_viz

#endif // PICKPLACE_VIZ__POSE_VIEW_HPP_
