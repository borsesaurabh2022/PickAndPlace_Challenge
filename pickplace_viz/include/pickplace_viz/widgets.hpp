// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#ifndef PICKPLACE_VIZ__WIDGETS_HPP_
#define PICKPLACE_VIZ__WIDGETS_HPP_

#include <QHeaderView>
#include <QLabel>
#include <QStringList>
#include <QTableWidget>

namespace pickplace_viz {

// status colours of the panel
constexpr const char *kGreen = "#2e7d32";
constexpr const char *kOrange = "#e65100";
constexpr const char *kRed = "#c62828";
constexpr const char *kGrey = "#757575";

// the outlines on the table in the 3D view, in their colours; each tab adds
// a bullet for its frames
constexpr const char *kTableLegend =
    "&bull; <b style='color:#4285f4'>camera_view</b>: what the camera "
    "sees<br>"
    "&bull; <b style='color:#00bcd4'>calibrated_area</b>: between the "
    "calibration points P1-P4";

/**
 * @brief Show a status text in the given colour
 */
inline void setStatus(QLabel *label, const QString &text, const char *color) {
  label->setText(text);
  label->setStyleSheet(QString("color: %1;").arg(color));
}

/**
 * @brief A read-only table with the given column headers
 */
inline QTableWidget *makeTable(const QStringList &headers) {
  auto *table = new QTableWidget(0, headers.size());
  table->setHorizontalHeaderLabels(headers);
  table->verticalHeader()->setVisible(false);
  table->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
  table->setEditTriggers(QAbstractItemView::NoEditTriggers);
  table->setSelectionMode(QAbstractItemView::NoSelection);
  return table;
}

/**
 * @brief A right-aligned table cell, optionally coloured
 */
inline QTableWidgetItem *cell(const QString &text,
                              const char *color = nullptr) {
  auto *item = new QTableWidgetItem(text);
  item->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
  if (color) {
    item->setForeground(QColor(color));
  }
  return item;
}

/**
 * @brief A grey hint line
 */
inline QLabel *hintLabel(const QString &text) {
  auto *label = new QLabel(text);
  label->setWordWrap(true);
  setStatus(label, text, kGrey);
  return label;
}

} // namespace pickplace_viz

#endif // PICKPLACE_VIZ__WIDGETS_HPP_
