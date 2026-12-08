// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
#ifndef STEREO_V4L2_CAMERA__USB_STREAM_WATCHDOG_HPP_
#define STEREO_V4L2_CAMERA__USB_STREAM_WATCHDOG_HPP_

#include <chrono>

namespace stereo_v4l2_camera
{
// Observes image integrity independently of IMU acceptance and subscriber demand.
class UsbStreamWatchdog
{
public:
  using Clock = std::chrono::steady_clock;
  UsbStreamWatchdog(Clock::time_point now, int startup_ms, int idle_ms)
  : opened_(now), last_payload_(now), last_frame_(now),
    startup_(startup_ms), idle_(idle_ms) {}

  void Payload(Clock::time_point now) {last_payload_ = now;}
  void Frame(Clock::time_point now) {last_frame_ = now; has_frame_ = true;}
  const char * Failure(Clock::time_point now) const
  {
    if (!has_frame_) {
      return now - opened_ > startup_ ? "USB startup timeout: no complete frame" : nullptr;
    }
    if (now - last_payload_ > idle_) {return "USB payload idle timeout";}
    return now - last_frame_ > idle_ ? "USB complete-frame idle timeout" : nullptr;
  }

private:
  Clock::time_point opened_, last_payload_, last_frame_;
  std::chrono::milliseconds startup_, idle_;
  bool has_frame_{false};
};
}  // namespace stereo_v4l2_camera
#endif  // STEREO_V4L2_CAMERA__USB_STREAM_WATCHDOG_HPP_
