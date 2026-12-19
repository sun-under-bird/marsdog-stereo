// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
#ifndef STEREO_V4L2_CAMERA__LEFT_COLOR_PIPELINE_HPP_
#define STEREO_V4L2_CAMERA__LEFT_COLOR_PIPELINE_HPP_

#include "stereo_v4l2_camera/frame_rate_limiter.hpp"

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <stdexcept>

namespace stereo_v4l2_camera
{
// Read just the logical left ROI, including a full-frame row stride. The input
// stays immutable so the gray and color workers can share the same pool lease.
inline void ConvertYuyvLeftToBgr(
  const uint8_t * source, std::size_t source_size, uint32_t width, uint32_t height,
  uint32_t stride, bool swap, uint8_t * output, std::size_t output_size,
  bool rotate_180 = false)
{
  if (!source || !output || width < 4 || width % 4 || height == 0 ||
    width > std::numeric_limits<int>::max() || height > std::numeric_limits<int>::max() ||
    stride < uint64_t(width) * 2 || source_size < uint64_t(stride) * height ||
    output_size < uint64_t(width / 2) * height * 3)
  {
    throw std::invalid_argument("invalid YUYV left-color buffer dimensions");
  }
  const auto half = width / 2;
  const auto * left = source + (swap ? std::size_t(half) * 2 : 0);
  const cv::Mat yuyv(height, half, CV_8UC2, const_cast<uint8_t *>(left), stride);
  cv::Mat bgr(height, half, CV_8UC3, output);
  cv::cvtColor(yuyv, bgr, cv::COLOR_YUV2BGR_YUY2);
  // Flipping packed YUYV pixels would exchange U and V within each pair.
  if (rotate_180) {cv::flip(bgr, bgr, -1);}
}
}  // namespace stereo_v4l2_camera
#endif  // STEREO_V4L2_CAMERA__LEFT_COLOR_PIPELINE_HPP_
