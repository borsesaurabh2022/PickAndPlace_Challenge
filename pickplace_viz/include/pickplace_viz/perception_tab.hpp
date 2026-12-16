// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#ifndef PICKPLACE_VIZ__PERCEPTION_TAB_HPP_
#define PICKPLACE_VIZ__PERCEPTION_TAB_HPP_

#include <QComboBox>
#include <QLabel>
#include <QPushButton>
#include <QTableWidget>
#include <QTimer>
#include <QWidget>

#include "pickplace_msgs/srv/detect_parts.hpp"
#include "rclcpp/rclcpp.hpp"

namespace pickplace_viz {

/**
 * @brief Tab to try out the perception on its own: detect the parts with a
 * chosen method and list them; RViz shows the annotated image
 */
class PerceptionTab : public QWidget {
  Q_OBJECT

public:
  /**
   * @brief A constructor for pickplace_viz::PerceptionTab
   * @param parent Parent widget
   */
  explicit PerceptionTab(QWidget *parent = nullptr);

  /**
   * @brief Talk to the perception through this node, e.g. the one of RViz
   * @param node Node for the service and parameter clients, spun by the caller
   */
  void setNode(const rclcpp::Node::SharedPtr &node);

private Q_SLOTS:
  void detect();
  void checkConnection();

private:
  void fetchSource();
  void showResult(const pickplace_msgs::srv::DetectParts::Response &response);

  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<pickplace_msgs::srv::DetectParts>::SharedPtr detect_client_;
  rclcpp::AsyncParametersClient::SharedPtr params_client_;
  bool connected_ = false;
  bool source_known_ = false;
  bool waiting_ = false;

  QLabel *connection_label_;
  QLabel *source_label_;
  QComboBox *method_box_;
  QPushButton *detect_button_;
  QLabel *result_label_;
  QTableWidget *parts_table_;
  QTimer *connection_timer_;
};

} // namespace pickplace_viz

#endif // PICKPLACE_VIZ__PERCEPTION_TAB_HPP_
