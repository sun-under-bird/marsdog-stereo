// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
#ifndef STEREO_V4L2_CAMERA__DEVICE_CLOCK_HPP_
#define STEREO_V4L2_CAMERA__DEVICE_CLOCK_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>

namespace stereo_v4l2_camera
{
class ClockMappingError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

// One mapping snapshot per accepted frame, shared by image and every IMU sample.
// Fixed offset remains the default. Optional rate correction estimates a rolling
// lower-delay envelope; it does not measure exposure latency or repair device time.
class DeviceClockMapper
{
public:
  explicit DeviceClockMapper(bool synchronize = false)
  : synchronize_(synchronize) {}

  void Anchor(int64_t device_us, int64_t host_ns)
  {
    Validate(device_us, host_ns);
    *this = DeviceClockMapper(synchronize_);
    offset_ns_ = host_ns - device_us * 1000;
    reference_us_ = device_us;
    reference_ns_ = host_ns;
  }

  bool IsAnchored() const {return offset_ns_.has_value();}
  double RatePpm() const {return static_cast<double>((rate_ - 1) * 1e6L);}
  double ResidualMs() const {return residual_ms_;}
  uint64_t Updates() const {return updates_;}
  std::size_t Points() const {return count_;}

  void ObserveFrame(int64_t frame_us, int64_t newest_us, int64_t host_ns)
  {
    Validate(frame_us, host_ns);
    if (!IsAnchored()) {
      Anchor(newest_us, host_ns);
      // Preserve the initial newest-sample anchor while estimating rate from the
      // less jittery camera PTS. This constant is never a physical delay estimate.
      observation_shift_ns_ = (newest_us - frame_us) * 1000;
    }
    if (synchronize_) {Observe(frame_us, host_ns - observation_shift_ns_);}
  }

  int64_t Map(int64_t device_us) const
  {
    if (!offset_ns_ || device_us <= 0 || device_us > std::numeric_limits<int64_t>::max() / 1000) {
      throw ClockMappingError("invalid or unanchored device timestamp");
    }
    if (synchronize_) {
      const long double value = Predict(device_us);
      if (value < 1 || value > std::numeric_limits<int64_t>::max()) {
        throw ClockMappingError("mapped timestamp overflow or negative time");
      }
      return std::llround(value);
    }
    const auto ns = device_us * 1000;
    if ((*offset_ns_ > 0 && ns > std::numeric_limits<int64_t>::max() - *offset_ns_) ||
      (*offset_ns_ < 0 && ns < -*offset_ns_))
    {
      throw ClockMappingError("mapped timestamp overflow or negative time");
    }
    return ns + *offset_ns_;
  }

private:
  struct Point {int64_t device_us{0}, residual_ns{0};};

  static void Validate(int64_t device_us, int64_t host_ns)
  {
    if (device_us <= 0 || host_ns <= 0 || device_us > std::numeric_limits<int64_t>::max() / 1000) {
      throw ClockMappingError("invalid clock observation");
    }
  }

  long double Predict(int64_t device_us) const
  {
    return reference_ns_ + static_cast<long double>(device_us - reference_us_) * 1000 * rate_;
  }

  void Fit(int64_t device_us)
  {
    if (count_ < 30) {return;}
    long double sx = 0, sy = 0, sxx = 0, sxy = 0;
    for (std::size_t i = 0; i < count_; ++i) {
      const long double x = static_cast<long double>(history_[i].device_us - device_us) / 1e6L;
      const long double y = history_[i].residual_ns;
      sx += x; sy += y; sxx += x * x; sxy += x * y;
    }
    const auto variance = sxx - sx * sx / count_;
    if (variance <= 0) {return;}
    const auto slope = (sxy - sx * sy / count_) / variance;
    if (std::abs(slope) > 1e6L) {
      throw ClockMappingError("USB clock rate exceeds +/-1000 ppm; inspect clocks/transport");
    }
    fitted_rate_ = 1 + slope / 1e9L;
    fitted_us_ = device_us;
    fitted_ns_ = static_cast<long double>(device_us * 1000 + *offset_ns_) +
      (sy - slope * sx) / count_;
    fitted_ = true;
    ++updates_;
  }

  void Observe(int64_t device_us, int64_t host_ns)
  {
    Validate(device_us, host_ns);
    if (last_us_) {
      if (device_us <= last_us_ || host_ns <= last_host_ns_) {
        throw ClockMappingError("USB clock observation regressed; publishing stopped");
      }
      const auto mismatch = static_cast<long double>(host_ns - last_host_ns_) -
        static_cast<long double>(device_us - last_us_) * 1000;
      if (std::abs(mismatch) > 500000000.L) {
        throw ClockMappingError("USB host clock/arrival discontinuity over 500 ms");
      }
    } else {
      origin_us_ = device_us;
    }
    const int64_t bucket = (device_us - origin_us_) / 1000000;
    const Point point{device_us, host_ns - (device_us * 1000 + *offset_ns_)};
    if (bucket != bucket_) {
      if (bucket_ >= 0) {
        history_[cursor_] = minimum_;
        cursor_ = (cursor_ + 1) % history_.size();
        count_ = std::min(count_ + 1, history_.size());
        Fit(device_us);
      }
      bucket_ = bucket;
      minimum_ = point;
    } else if (point.residual_ns < minimum_.residual_ns) {
      minimum_ = point;
    }
    if (fitted_ && last_us_) {
      const auto prediction = Predict(device_us);
      const auto target = fitted_ns_ +
        static_cast<long double>(device_us - fitted_us_) * 1000 * fitted_rate_;
      // Slew phase by at most 1 ms per elapsed device second. Never clamp a
      // regressed raw timestamp to make it look valid; the caller checks order.
      const long double limit = device_us - last_us_;
      reference_ns_ = prediction + std::clamp(target - prediction, -limit, limit);
      reference_us_ = device_us;
      rate_ = fitted_rate_;
    }
    residual_ms_ = static_cast<double>((host_ns - Predict(device_us)) / 1e6L);
    last_us_ = device_us;
    last_host_ns_ = host_ns;
  }

  bool synchronize_{false}, fitted_{false};
  std::optional<int64_t> offset_ns_;
  int64_t reference_us_{0}, observation_shift_ns_{0};
  long double reference_ns_{0}, rate_{1}, fitted_ns_{0}, fitted_rate_{1};
  int64_t fitted_us_{0}, last_us_{0}, last_host_ns_{0}, origin_us_{0}, bucket_{-1};
  std::array<Point, 120> history_{};
  Point minimum_{};
  std::size_t count_{0}, cursor_{0};
  uint64_t updates_{0};
  double residual_ms_{0};
};
}  // namespace stereo_v4l2_camera
#endif  // STEREO_V4L2_CAMERA__DEVICE_CLOCK_HPP_
