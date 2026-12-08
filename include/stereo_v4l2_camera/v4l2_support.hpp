// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
#ifndef STEREO_V4L2_CAMERA__V4L2_SUPPORT_HPP_
#define STEREO_V4L2_CAMERA__V4L2_SUPPORT_HPP_

#include <linux/videodev2.h>
#include <poll.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>

namespace stereo_v4l2_camera
{
// Replaceable operating-system boundary. Tests inject memory and events only.
class V4l2Api
{
public:
  virtual ~V4l2Api() = default;
  virtual int Open(const std::string & path);
  virtual int Ioctl(int fd, unsigned long request, void * argument);
  virtual int Poll(pollfd * descriptor, int timeout_ms);
  virtual void * Map(int fd, std::size_t length, uint32_t offset);
  virtual int Unmap(void * address, std::size_t length);
  virtual int Close(int fd);
};

inline bool ValidV4l2Payload(
  const v4l2_buffer & buffer, std::size_t mapped_length, uint32_t format,
  uint32_t stride, uint32_t height)
{
  return !(buffer.flags & V4L2_BUF_FLAG_ERROR) && buffer.bytesused != 0 &&
         buffer.bytesused <= mapped_length && buffer.bytesused <= 32U * 1024U * 1024U &&
         (format == V4L2_PIX_FMT_MJPEG || buffer.bytesused >= uint64_t(stride) * height);
}

class ExposureRange
{
public:
  void Configure(int minimum, int maximum, int step, int requested_min, int requested_max)
  {
    if (step <= 0 || minimum < 0 || maximum < minimum) {
      throw std::invalid_argument("曝光控件范围或步长无效");
    }
    origin_ = minimum;
    step_ = step;
    const int64_t low = std::max(minimum, requested_min);
    const int64_t high = requested_max > 0 ? std::min(maximum, requested_max) : maximum;
    minimum_ = origin_ + ((low - origin_ + step_ - 1) / step_) * step_;
    maximum_ = origin_ + ((high - origin_) / step_) * step_;
    if (low > high || minimum_ > maximum_ || maximum_ > high) {
      throw std::invalid_argument("软件曝光范围内没有硬件支持的取值");
    }
  }

  bool Contains(int value) const
  {
    return value >= minimum_ && value <= maximum_ && (int64_t(value) - origin_) % step_ == 0;
  }
  int Next(double requested, int current, bool brighter) const
  {
    const double bounded = std::clamp(requested, double(minimum_), double(maximum_));
    int64_t value = origin_ + std::llround((bounded - origin_) / step_) * step_;
    value = std::clamp(value, minimum_, maximum_);
    if (value == current) {
      value = std::clamp(int64_t(current) + (brighter ? step_ : -step_), minimum_, maximum_);
    }
    return static_cast<int>(value);
  }
  int Minimum() const {return static_cast<int>(minimum_);}
  int Maximum() const {return static_cast<int>(maximum_);}

private:
  int64_t origin_{0}, step_{1}, minimum_{0}, maximum_{0};
};
}  // namespace stereo_v4l2_camera
#endif  // STEREO_V4L2_CAMERA__V4L2_SUPPORT_HPP_
