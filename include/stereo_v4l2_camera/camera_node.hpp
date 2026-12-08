// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
#ifndef STEREO_V4L2_CAMERA__CAMERA_NODE_HPP_
#define STEREO_V4L2_CAMERA__CAMERA_NODE_HPP_
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include "stereo_v4l2_camera/usb_camera.hpp"
#include "stereo_v4l2_camera/v4l2_support.hpp"

namespace stereo_v4l2_camera
{
std::shared_ptr<rclcpp::Node> MakeCameraNode(
  const rclcpp::NodeOptions & options = rclcpp::NodeOptions(),
  std::unique_ptr<UsbCaptureSource> source = {});
std::shared_ptr<rclcpp::Node> MakeV4l2CameraNode(
  const rclcpp::NodeOptions & options, std::shared_ptr<V4l2Api> api);
}  // namespace stereo_v4l2_camera
#endif  // STEREO_V4L2_CAMERA__CAMERA_NODE_HPP_
