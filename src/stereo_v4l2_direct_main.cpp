// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
#include "stereo_v4l2_camera/camera_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(stereo_v4l2_camera::MakeCameraNode());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("stereo_v4l2_camera"), "[启动失败] %s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
