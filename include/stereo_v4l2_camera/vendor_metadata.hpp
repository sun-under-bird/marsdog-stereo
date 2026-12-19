// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
#ifndef STEREO_V4L2_CAMERA__VENDOR_METADATA_HPP_
#define STEREO_V4L2_CAMERA__VENDOR_METADATA_HPP_

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "stereo_v4l2_camera/device_clock.hpp"

namespace stereo_v4l2_camera
{
constexpr std::size_t kVendorMetadataSize = 1024;
constexpr std::size_t kExtendedVendorMetadataSize = 2048;
constexpr std::size_t kMaxVendorImuSamples = 20;
constexpr std::size_t kMaxUsbImageBytes = 32U * 1024U * 1024U;

// Preserve malformed records before parsing. Valid ASCII records are unchanged;
// otherwise encode the entire block (including padding) reversibly in ROS String.
inline std::string RawMetadataText(const uint8_t * data, std::size_t size)
{
  if (!data || size > kExtendedVendorMetadataSize) {
    throw std::invalid_argument("raw metadata exceeds bounded storage");
  }
  const auto end = std::find(data, data + size, uint8_t{0});
  if (end != data + size &&
    std::all_of(end, data + size, [](uint8_t c) {return c == 0;}) &&
    std::all_of(data, end, [](uint8_t c) {return c <= 127;}))
  {
    return std::string(reinterpret_cast<const char *>(data), end - data);
  }
  std::string result = "U2SC132_RAW_HEX:";
  result.reserve(result.size() + size * 2);
  constexpr char digits[] = "0123456789abcdef";
  for (std::size_t i = 0; i < size; ++i) {
    result.push_back(digits[data[i] >> 4]);
    result.push_back(digits[data[i] & 15]);
  }
  return result;
}

struct RawImuSample
{
  int64_t timestamp_us{0};
  std::array<int16_t, 3> gyro{};
  std::array<int16_t, 3> accel{};
  uint16_t temperature{0};  // Wire value only: sensor interpretation is not assumed.
};

struct VendorMetadata
{
  uint64_t frame_id{0};
  uint64_t exposure_us{0};
  int64_t timestamp_us{0};
  std::string text;
  std::vector<RawImuSample> samples;
};

struct SiImuSample
{
  std::array<double, 3> angular_velocity{};
  std::array<double, 3> linear_acceleration{};
};

inline SiImuSample ConvertImuToSi(
  const RawImuSample & raw, double gyro_lsb_per_deg_s, double accel_lsb_per_g)
{
  if (!std::isfinite(gyro_lsb_per_deg_s) || gyro_lsb_per_deg_s <= 0 ||
    !std::isfinite(accel_lsb_per_g) || accel_lsb_per_g <= 0 ||
    !std::isfinite(32768.0 * 9.80665 / accel_lsb_per_g) ||
    !std::isfinite(32768.0 / gyro_lsb_per_deg_s))
  {
    throw std::invalid_argument("manufacturer-confirmed finite positive IMU sensitivities required");
  }
  SiImuSample result;
  constexpr double radians_per_degree = 0.017453292519943295;
  for (std::size_t axis = 0; axis < 3; ++axis) {
    result.angular_velocity[axis] = raw.gyro[axis] / gyro_lsb_per_deg_s * radians_per_degree;
    result.linear_acceleration[axis] = raw.accel[axis] / accel_lsb_per_g * 9.80665;
  }
  return result;
}

inline std::string_view Trim(std::string_view value)
{
  constexpr auto whitespace = " \r\n\t";
  const auto first = value.find_first_not_of(whitespace);
  return first == std::string_view::npos ? std::string_view{} :
         value.substr(first, value.find_last_not_of(whitespace) - first + 1);
}

template<typename T>
T ParseInteger(std::string_view value)
{
  if (value.empty()) {throw std::runtime_error("empty metadata integer");}
  T result{};
  const auto parsed = std::from_chars(value.data(), value.data() + value.size(), result);
  if (parsed.ec != std::errc{} || parsed.ptr != value.data() + value.size()) {
    throw std::runtime_error("invalid or out-of-range metadata integer");
  }
  return result;
}

inline int64_t ParseTimestampUs(std::string_view value)
{
  const auto dot = value.find('.');
  if (dot == std::string_view::npos || value.size() - dot - 1 != 6) {
    throw std::runtime_error("timestamp must contain six microsecond digits");
  }
  const auto seconds = ParseInteger<uint64_t>(value.substr(0, dot));
  const auto micros = ParseInteger<uint32_t>(value.substr(dot + 1));
  constexpr uint64_t limit = std::numeric_limits<int64_t>::max() / 1000;
  if (micros >= 1000000 || seconds > (limit - micros) / 1000000) {
    throw std::runtime_error("timestamp exceeds nanosecond representation");
  }
  return static_cast<int64_t>(seconds * 1000000 + micros);
}

inline VendorMetadata ParseVendorMetadata(const uint8_t * data, std::size_t size)
{
  if ((size != kVendorMetadataSize && size != kExtendedVendorMetadataSize) || data == nullptr) {
    throw std::runtime_error("expected a complete 1024/2048-byte vendor block, not UVCH metadata");
  }
  const auto end = std::find(data, data + size, uint8_t{0});
  if (end == data + size || std::any_of(end, data + size, [](uint8_t c) {return c != 0;})) {
    throw std::runtime_error("missing NUL terminator or nonzero vendor padding");
  }
  if (std::any_of(data, end, [](uint8_t c) {return c > 127;})) {
    throw std::runtime_error("vendor metadata is not ASCII");
  }
  VendorMetadata result;
  result.text.assign(reinterpret_cast<const char *>(data), static_cast<std::size_t>(end - data));
  const auto text = Trim(result.text);
  if (text.empty() || text.front() != '$' || text.back() != '$') {
    throw std::runtime_error("missing vendor dollar delimiters");
  }
  std::vector<std::string_view> parts;
  std::size_t offset = 0;
  while (offset <= text.size()) {
    const auto next = text.find('$', offset);
    const auto part = Trim(
      text.substr(
        offset,
        next == std::string_view::npos ? next : next - offset));
    if (!part.empty()) {
      parts.push_back(part);
    }
    if (next == std::string_view::npos) {break;}
    offset = next + 1;
  }
  const std::size_t max_samples = size == kVendorMetadataSize ? 10 : kMaxVendorImuSamples;
  if (parts.empty() || parts.size() > max_samples + 1) {
    throw std::runtime_error("missing frame header or too many IMU samples for vendor block size");
  }
  std::istringstream header{std::string(parts.front())};
  std::string fid, exposure, pts, extra;
  if (!(header >> fid >> exposure >> pts) || (header >> extra) ||
    fid.rfind("FID-", 0) != 0 || exposure.rfind("expTime-", 0) != 0 ||
    pts.rfind("PTS-", 0) != 0)
  {
    throw std::runtime_error("invalid vendor frame header");
  }
  result.frame_id = ParseInteger<uint64_t>(std::string_view(fid).substr(4));
  result.exposure_us = ParseInteger<uint64_t>(std::string_view(exposure).substr(8));
  result.timestamp_us = ParseTimestampUs(std::string_view(pts).substr(4));
  for (std::size_t i = 1; i < parts.size(); ++i) {
    std::array<std::string_view, 8> fields;
    auto remaining = parts[i];
    for (std::size_t field = 0; field < fields.size(); ++field) {
      const auto comma = remaining.find(',');
      if ((field < 7) != (comma != std::string_view::npos)) {
        throw std::runtime_error("IMU record must contain eight fields");
      }
      fields[field] = Trim(remaining.substr(0, comma));
      if (comma != std::string_view::npos) {remaining.remove_prefix(comma + 1);}
    }
    RawImuSample sample;
    sample.timestamp_us = ParseTimestampUs(fields[0]);
    for (std::size_t axis = 0; axis < 3; ++axis) {
      sample.gyro[axis] = ParseInteger<int16_t>(fields[axis + 1]);
      sample.accel[axis] = ParseInteger<int16_t>(fields[axis + 4]);
    }
    sample.temperature = ParseInteger<uint16_t>(fields[7]);
    result.samples.push_back(sample);
  }
  return result;
}

struct UsbStereoFrame
{
  std::vector<uint8_t> image;
  std::array<uint8_t, kExtendedVendorMetadataSize> metadata{};
  int64_t first_payload_host_ns{0};
  std::size_t metadata_size{0};
};

// Input is a complete UVC bulk payload, including its original payload header.
// Standard Linux UVCH records are deliberately not accepted here.
class VendorPayloadAssembler
{
public:
  explicit VendorPayloadAssembler(
    std::size_t max_image_bytes = kMaxUsbImageBytes, bool allow_metadata_free = false,
    bool independent = false)
  : max_image_bytes_(max_image_bytes), allow_metadata_free_(allow_metadata_free), independent_(
      independent) {}

  void Reset()
  {
    discard_metadata_ = false;
    frame_.image.clear();
    frame_.metadata.fill(0);
    frame_.metadata_size = 0;
    frame_.first_payload_host_ns = 0;
    metadata_size_ = 0;
    fragments_ = 0;
    pts_.reset();
    rejected_pts_.reset();
  }

  uint64_t IncompleteFrameCount() const {return incomplete_frames_;}

  void ReserveImageBytes(std::size_t size)
  {
    if (size > max_image_bytes_) {throw std::invalid_argument("image reserve exceeds bound");}
    frame_.image.reserve(size);
  }

  // Call only after EOF. The consumer can swap its last free image buffer into
  // the completed frame, returning capacity without copying pixels or aliasing it.
  void RecycleImageBuffer(std::vector<uint8_t> buffer)
  {
    if (pts_) {throw std::logic_error("cannot recycle into an incomplete frame");}
    if (buffer.capacity() > frame_.image.capacity()) {frame_.image = std::move(buffer);}
    frame_.image.clear();
  }

  std::optional<UsbStereoFrame> Feed(const uint8_t * data, std::size_t size, int64_t host_ns)
  {
    try {
      return FeedChecked(data, size, host_ns);
    } catch (...) {
      const auto rejected = pts_ ? pts_ : rejected_pts_;
      const bool eof = data && size >= 2 && (data[1] & 2) != 0;
      Reset();
      // A broken frame may still deliver plain image packets. Discard its tail
      // before considering an image without any vendor fragments.
      if (allow_metadata_free_ && !eof) {rejected_pts_ = rejected;}
      throw;
    }
  }

private:
  bool MetadataComplete() const
  {
    return (fragments_ == 5 && metadata_size_ == kVendorMetadataSize) ||
           (fragments_ == 9 && metadata_size_ == kExtendedVendorMetadataSize);
  }

  std::optional<UsbStereoFrame> FeedChecked(
    const uint8_t * data, std::size_t size, int64_t host_ns)
  {
    if (data == nullptr || size < 12 || data[0] < 12 || data[0] > size ||
      (data[1] & 0x0c) != 0x0c || (data[1] & 0x40) != 0)
    {
      throw std::runtime_error("invalid/error U2SC132 UVC payload header");
    }
    const auto header_size = static_cast<std::size_t>(data[0]);
    const bool end_of_frame = (data[1] & 2) != 0;
    if (header_size == 12 && size == header_size && !end_of_frame) {
      // A header without data or EOF must not change the frame's assembly state.
      return std::nullopt;
    }
    uint32_t pts = 0;
    for (unsigned i = 0; i < 4; ++i) {pts |= uint32_t(data[2 + i]) << (8 * i);}
    if (rejected_pts_) {
      if (*rejected_pts_ == pts) {
        if (end_of_frame) {rejected_pts_.reset();}
        return std::nullopt;
      }
      rejected_pts_.reset();
    }
    if (pts_ && *pts_ != pts) {
      ++incomplete_frames_;
      Reset();  // Missing EOF: discard the incomplete previous image and metadata together.
    }
    if (!pts_) {
      pts_ = pts;
      frame_.first_payload_host_ns = host_ns;
    }
    const auto extension_size = header_size - 12;
    // An invalid vendor extension cannot invalidate a complete YUYV image.
    // Standard UVC header, EOF, PTS and pixel count checks remain mandatory.
    if (independent_ && !discard_metadata_) {
      if (extension_size != 0) {
        const bool valid = (header_size == 255 && fragments_ < 8) ||
          (header_size == 64 && fragments_ == 4) || (header_size == 116 && fragments_ == 8);
        discard_metadata_ = MetadataComplete() || !valid ||
          (!fragments_ && !frame_.image.empty()) ||
          metadata_size_ + extension_size > frame_.metadata.size();
      } else if (!MetadataComplete()) {
        discard_metadata_ = true;
      }
      if (discard_metadata_) {frame_.metadata_size = 0;}
    }
    if (discard_metadata_) {
      // Ignore remaining extension bytes until the next image.
    } else if (extension_size != 0) {
      // The short terminal header disambiguates the two observed wire layouts.
      const bool supported_fragment = (header_size == 255 && fragments_ < 8) ||
        (header_size == 64 && fragments_ == 4) || (header_size == 116 && fragments_ == 8);
      if (MetadataComplete() || !supported_fragment ||
        (fragments_ == 0 && !frame_.image.empty()) ||
        metadata_size_ + extension_size > frame_.metadata.size())
      {
        throw std::runtime_error("incomplete or unexpected vendor metadata fragmentation");
      }
      std::copy(data + 12, data + header_size, frame_.metadata.begin() + metadata_size_);
      metadata_size_ += extension_size;
      frame_.metadata_size = metadata_size_;
      ++fragments_;
    } else if (!MetadataComplete() && !(allow_metadata_free_ && fragments_ == 0)) {
      throw std::runtime_error("vendor metadata fragments missing before image payload");
    }
    if (size - header_size > max_image_bytes_ - frame_.image.size()) {
      throw std::runtime_error("USB image exceeds configured memory bound");
    }
    frame_.image.insert(frame_.image.end(), data + header_size, data + size);
    if (!end_of_frame) {return std::nullopt;}
    if (independent_ && !MetadataComplete()) {frame_.metadata_size = 0;}
    if (frame_.image.empty() ||
      (!independent_ && !MetadataComplete() && !(allow_metadata_free_ && fragments_ == 0)))
    {
      throw std::runtime_error("EOF without a complete image and vendor metadata");
    }
    auto completed = std::move(frame_);
    Reset();
    return completed;
  }

  std::size_t max_image_bytes_;
  bool allow_metadata_free_;
  bool independent_;
  bool discard_metadata_{false};
  UsbStereoFrame frame_;
  std::size_t metadata_size_{0};
  std::size_t fragments_{0};
  std::optional<uint32_t> pts_;
  std::optional<uint32_t> rejected_pts_;
  uint64_t incomplete_frames_{0};  // Missing EOF followed by a new PTS, not shutdown tail.
};

struct TimelineResult
{
  bool accepted{false};
  bool imu_gap{false};
  std::array<bool, kMaxVendorImuSamples> imu_duplicate_mask{};
  std::size_t imu_duplicate_samples{0};
  uint64_t missing_frames{0};
  std::string reason;
};

class VendorTimeline
{
public:
  bool check_imu{false};
  bool stop_on_imu_gap{true};
  bool require_exposure{true};
  int64_t max_imu_gap_us{20000};
  int64_t max_imu_frame_offset_us{100000};

  void Reset()
  {
    frame_timestamp_us_.reset();
    last_imu_sample_.reset();
    frame_id_.reset();
    fault_.clear();
  }

  void LatchFault(const std::string & reason) {fault_ = reason;}
  bool HasPublishedData() const {return frame_timestamp_us_.has_value();}
  bool IsFaulted() const {return !fault_.empty();}

  TimelineResult Check(const VendorMetadata & frame)
  {
    TimelineResult result;
    if (!fault_.empty()) {result.reason = fault_; return result;}
    if (frame.timestamp_us <= 0 || (require_exposure && frame.exposure_us == 0)) {
      result.reason = "invalid frame timestamp or zero exposure";
      return result;
    }
    if (frame_timestamp_us_ &&
      (frame.timestamp_us <= *frame_timestamp_us_ || frame.frame_id <= *frame_id_))
    {
      result.reason = "vendor frame timestamp/frame counter did not increase";
      return result;
    }
    if (check_imu) {
      if (frame.samples.empty()) {result.reason = "no IMU samples"; return result;}
      if (frame.samples.size() > kMaxVendorImuSamples) {
        result.reason = "too many IMU samples";
        return result;
      }
      auto previous = last_imu_sample_;
      for (std::size_t i = 0; i < frame.samples.size(); ++i) {
        const auto & sample = frame.samples[i];
        const auto relative = sample.timestamp_us - frame.timestamp_us;
        if (sample.timestamp_us <= 0 ||
          (previous && sample.timestamp_us < previous->timestamp_us) ||
          relative < -max_imu_frame_offset_us || relative > max_imu_frame_offset_us)
        {
          result.reason = "IMU timestamp regressed or lies outside the frame time window";
          return result;
        }
        if (previous && sample.timestamp_us == previous->timestamp_us) {
          if (sample.gyro != previous->gyro || sample.accel != previous->accel ||
            sample.temperature != previous->temperature)
          {
            result.reason = "IMU timestamp repeated with different sample values";
            return result;
          }
          // An exact retransmission carries no new measurement. Keep this frame
          // and its other samples, preserving the manufacturer text unchanged.
          result.imu_duplicate_mask[i] = true;
          ++result.imu_duplicate_samples;
          continue;
        }
        if (previous && sample.timestamp_us - previous->timestamp_us > max_imu_gap_us) {
          result.imu_gap = true;
        }
        previous = sample;
      }
      if (result.imu_gap && stop_on_imu_gap) {
        fault_ = "IMU gap: publishing stopped; restart driver and reset fusion after investigation";
        result.reason = fault_;
        return result;
      }
    }
    if (frame_id_) {result.missing_frames = frame.frame_id - *frame_id_ - 1;}
    frame_timestamp_us_ = frame.timestamp_us;
    frame_id_ = frame.frame_id;
    if (check_imu) {last_imu_sample_ = frame.samples.back();}
    result.accepted = true;
    return result;
  }

private:
  std::optional<int64_t> frame_timestamp_us_;
  std::optional<RawImuSample> last_imu_sample_;
  std::optional<uint64_t> frame_id_;
  std::string fault_;
};

}  // namespace stereo_v4l2_camera
#endif  // STEREO_V4L2_CAMERA__VENDOR_METADATA_HPP_
