// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#ifndef PICKPLACE_VIZ__CELL_PANEL_HPP_
#define PICKPLACE_VIZ__CELL_PANEL_HPP_

#include <QTabWidget>

#include "pickplace_viz/calibration_tab.hpp"
#include "pickplace_viz/cycle_tab.hpp"
#include "pickplace_viz/perception_tab.hpp"
#include "rviz_common/config.hpp"
#include "rviz_common/panel.hpp"

namespace pickplace_viz {

/**
 * @brief RViz panel to try out the cell, one tab per part of the pipeline
 */
class CellPanel : public rviz_common::Panel {
  Q_OBJECT

public:
  /**
   * @brief A constructor for pickplace_viz::CellPanel
   * @param parent Parent widget
   */
  explicit CellPanel(QWidget *parent = nullptr);

  /**
   * @brief Hand RViz's node to the tabs; RViz spins it
   */
  void onInitialize() override;

  /**
   * @brief Keep the open tab in the RViz config
   */
  void save(rviz_common::Config config) const override;
  void load(const rviz_common::Config &config) override;

private:
  QTabWidget *tabs_;
  PerceptionTab *perception_tab_;
  CalibrationTab *calibration_tab_;
  CycleTab *cycle_tab_;
};

} // namespace pickplace_viz

#endif // PICKPLACE_VIZ__CELL_PANEL_HPP_
