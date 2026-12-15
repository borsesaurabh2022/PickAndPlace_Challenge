// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#ifndef PICKPLACE_VIZ__CALIBRATION_TAB_HPP_
#define PICKPLACE_VIZ__CALIBRATION_TAB_HPP_

#include <QComboBox>
#include <QDoubleSpinBox>
#include <QLabel>
#include <QPushButton>
#include <QTableWidget>
#include <QTimer>
#include <QWidget>

#include <memory>
#include <string>
#include <vector>

#include "pickplace_msgs/srv/get_pick_targets.hpp"
#include "pickplace_msgs/srv/pixel_to_robot.hpp"
#include "pickplace_viz/pose_view.hpp"
#include "rclcpp/rclcpp.hpp"

namespace pickplace_viz {

/**
 * @brief Tab to try out the calibration on its own: check the fit on the
 * calibration points, convert a pixel and get the pick targets of the parts;
 * RViz shows the targets on the camera image and on the table
 */
class CalibrationTab : public QWidget {
  Q_OBJECT

public:
  /**
   * @brief A constructor for pickplace_viz::CalibrationTab
   * @param parent Parent widget
   */
  explicit CalibrationTab(QWidget *parent = nullptr);

  /**
   * @brief Talk to the calibration through this node, e.g. the one of RViz
   * @param node Node for the clients and the views, spun by the caller
   */
  void setNode(const rclcpp::Node::SharedPtr &node);

private Q_SLOTS:
  void checkConnection();
  void convert();
  void getPickTargets();

private:
  struct Check; // the calibration points on their way through pixel_to_robot

  void fetchCalibration();
  void checkPoints(const std::shared_ptr<Check> &check);
  void showCheck(const Check &check);
  void
  showConversion(const pickplace_msgs::srv::PixelToRobot::Response &response);
  void
  showTargets(const pickplace_msgs::srv::GetPickTargets::Response &response);

  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<pickplace_msgs::srv::PixelToRobot>::SharedPtr pixel_client_;
  rclcpp::Client<pickplace_msgs::srv::GetPickTargets>::SharedPtr
      targets_client_;
  rclcpp::AsyncParametersClient::SharedPtr params_client_;
  std::unique_ptr<PoseView> pose_view_;
  bool connected_ = false;
  bool calibration_known_ = false;
  bool converting_ = false;
  bool getting_targets_ = false;

  QLabel *connection_label_;
  QLabel *check_label_;
  QTableWidget *check_table_;
  QDoubleSpinBox *u_box_;
  QDoubleSpinBox *v_box_;
  QDoubleSpinBox *angle_box_;
  QPushButton *convert_button_;
  QLabel *convert_label_;
  QComboBox *method_box_;
  QPushButton *targets_button_;
  QLabel *targets_label_;
  QTableWidget *targets_table_;
  QTimer *connection_timer_;
};

} // namespace pickplace_viz

#endif // PICKPLACE_VIZ__CALIBRATION_TAB_HPP_
