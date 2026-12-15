// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#include "pickplace_viz/cell_panel.hpp"

#include <QVBoxLayout>

#include "pluginlib/class_list_macros.hpp"
#include "rviz_common/display_context.hpp"

namespace pickplace_viz {

CellPanel::CellPanel(QWidget *parent) : rviz_common::Panel(parent) {
  tabs_ = new QTabWidget;
  perception_tab_ = new PerceptionTab;
  calibration_tab_ = new CalibrationTab;
  cycle_tab_ = new CycleTab;
  tabs_->addTab(perception_tab_, "Perception");
  tabs_->addTab(calibration_tab_, "Calibration");
  tabs_->addTab(cycle_tab_, "Cycle");

  auto *layout = new QVBoxLayout(this);
  layout->setContentsMargins(0, 0, 0, 0);
  layout->addWidget(tabs_);
}

void CellPanel::onInitialize() {
  auto node =
      getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  perception_tab_->setNode(node);
  calibration_tab_->setNode(node);
  cycle_tab_->setNode(node);
}

void CellPanel::save(rviz_common::Config config) const {
  rviz_common::Panel::save(config);
  config.mapSetValue("Tab", tabs_->currentIndex());
}

void CellPanel::load(const rviz_common::Config &config) {
  rviz_common::Panel::load(config);
  int tab = 0;
  if (config.mapGetInt("Tab", &tab)) {
    tabs_->setCurrentIndex(tab);
  }
}

} // namespace pickplace_viz

PLUGINLIB_EXPORT_CLASS(pickplace_viz::CellPanel, rviz_common::Panel)
