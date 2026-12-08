// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
#ifndef STEREO_V4L2_CAMERA__FRAME_RATE_LIMITER_HPP_
#define STEREO_V4L2_CAMERA__FRAME_RATE_LIMITER_HPP_
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <stdexcept>
namespace stereo_v4l2_camera
{
// Select source frames, independently of callback arrival jitter. A 1% tolerance
// keeps a nominal 15 Hz source at 15 Hz instead of beating against another timer.
// Unequal rates retain phase accumulation (e.g. 20 -> 15 Hz, not 20 -> 10 Hz).
class SourceFrameRateLimiter
{
public:
  explicit SourceFrameRateLimiter(int fps)
  {
    if (fps < 1 || fps > 1000000) {throw std::invalid_argument("invalid source frame rate");}
    period_ns_ = 1000000000LL / fps;
  }

  bool Select(int64_t stamp_ns)
  {
    if (stamp_ns <= 0 || stamp_ns > std::numeric_limits<int64_t>::max() - period_ns_) {
      throw std::invalid_argument("invalid source time");
    }
    if (previous_ns_ && stamp_ns <= previous_ns_) {return false;}
    const int64_t tolerance = period_ns_ / 100;
    if (next_ns_ && stamp_ns < next_ns_ - tolerance) {return false;}
    const int64_t step = stamp_ns - previous_ns_;
    if (!previous_ns_ || std::abs(step - period_ns_) <= tolerance) {
      next_ns_ = stamp_ns + period_ns_;
    } else {
      next_ns_ += ((stamp_ns + tolerance - next_ns_) / period_ns_ + 1) * period_ns_;
    }
    previous_ns_ = stamp_ns;
    return true;
  }

private:
  int64_t period_ns_{0}, previous_ns_{0}, next_ns_{0};
};

}  // namespace stereo_v4l2_camera
#endif  // STEREO_V4L2_CAMERA__FRAME_RATE_LIMITER_HPP_
