// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
#ifndef STEREO_V4L2_CAMERA__CALIBRATION_HPP_
#define STEREO_V4L2_CAMERA__CALIBRATION_HPP_

#include <sensor_msgs/msg/camera_info.hpp>
#include <string>

namespace stereo_v4l2_camera
{
struct CameraCalibration
{
  sensor_msgs::msg::CameraInfo info;
  bool calibrated{false};
  std::string error;
};

// Commit a complete calibration or return a wholly uncalibrated message.
// This function never initializes ROS, opens a camera or synthesizes a baseline.
CameraCalibration LoadCameraCalibration(
  const std::string & path, unsigned width, unsigned height, const std::string & frame_id);
}  // namespace stereo_v4l2_camera
#endif  // STEREO_V4L2_CAMERA__CALIBRATION_HPP_
