// Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.

#ifndef PICKPLACE_VIZ__ERROR_CODES_HPP_
#define PICKPLACE_VIZ__ERROR_CODES_HPP_

#include <QString>

#include <string>

#include "pickplace_msgs/msg/error_codes.hpp"

namespace pickplace_viz {

/**
 * @brief Name of a code of pickplace_msgs/ErrorCodes, e.g. NO_IMAGE for 201
 */
inline QString codeName(uint16_t code) {
  using pickplace_msgs::msg::ErrorCodes;
  switch (code) {
  case ErrorCodes::NONE:
    return "NONE";
  case ErrorCodes::WEBCAM_MISSING:
    return "WEBCAM_MISSING";
  case ErrorCodes::WEBCAM_READ_FAILED:
    return "WEBCAM_READ_FAILED";
  case ErrorCodes::CAMERA_UNAVAILABLE:
    return "CAMERA_UNAVAILABLE";
  case ErrorCodes::IMAGE_MISSING:
    return "IMAGE_MISSING";
  case ErrorCodes::IMAGE_UNREADABLE:
    return "IMAGE_UNREADABLE";
  case ErrorCodes::NO_IMAGE:
    return "NO_IMAGE";
  case ErrorCodes::INVALID_IMAGE:
    return "INVALID_IMAGE";
  case ErrorCodes::INVALID_METHOD:
    return "INVALID_METHOD";
  case ErrorCodes::NO_PARTS_FOUND:
    return "NO_PARTS_FOUND";
  case ErrorCodes::CALIBRATION_INVALID:
    return "CALIBRATION_INVALID";
  case ErrorCodes::OUTSIDE_CALIBRATED_AREA:
    return "OUTSIDE_CALIBRATED_AREA";
  case ErrorCodes::PERCEPTION_UNAVAILABLE:
    return "PERCEPTION_UNAVAILABLE";
  case ErrorCodes::EMERGENCY_STOP:
    return "EMERGENCY_STOP";
  case ErrorCodes::POSE_UNREACHABLE:
    return "POSE_UNREACHABLE";
  case ErrorCodes::RESET_REQUIRED:
    return "RESET_REQUIRED";
  case ErrorCodes::PART_TIMEOUT:
    return "PART_TIMEOUT";
  case ErrorCodes::GRIP_FAILED:
    return "GRIP_FAILED";
  case ErrorCodes::SERVER_UNAVAILABLE:
    return "SERVER_UNAVAILABLE";
  case ErrorCodes::GOAL_REJECTED:
    return "GOAL_REJECTED";
  default:
    return QString::number(code);
  }
}

/**
 * @brief An error as the nodes log it: "[NAME] : message"
 */
inline QString errorText(uint16_t code, const std::string &message) {
  return QString("[%1] : %2")
      .arg(codeName(code), QString::fromStdString(message));
}

} // namespace pickplace_viz

#endif // PICKPLACE_VIZ__ERROR_CODES_HPP_
