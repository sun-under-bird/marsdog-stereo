// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
// Explicitly enabled ROS transport checks. The injected source never opens hardware.
#include <gtest/gtest.h>
#include "stereo_v4l2_camera/camera_node.hpp"
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/string.hpp>
#include <rcl/publisher.h>
#include <rcutils/logging.h>
#include <dlfcn.h>

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <deque>
#include <functional>
#include <iomanip>
#include <map>
#include <mutex>
#include <sstream>
#include <thread>

namespace camera_test
{
struct PublishGate
{
  std::string topic;
  std::mutex mutex;
  std::condition_variable changed;
  std::atomic<bool> entered{false};
  bool released{false};
  bool fail{false};
  bool Wait()
  {
    std::unique_lock<std::mutex> lock(mutex);
    entered.store(true);
    // A broken test cannot leave node destruction blocked forever.
    changed.wait_for(lock, std::chrono::seconds(5), [this]() {return released;});
    return fail;
  }
  void Release()
  {
    std::lock_guard<std::mutex> lock(mutex);
    released = true;
    changed.notify_all();
  }
};
std::shared_ptr<PublishGate> publish_gate;
struct ScopedPublishGate
{
  explicit ScopedPublishGate(const std::string & topic, bool fail = false)
  : gate(std::make_shared<PublishGate>())
  {
    gate->topic = topic;
    gate->fail = fail;
    std::atomic_store(&publish_gate, gate);
  }
  ~ScopedPublishGate()
  {
    gate->Release();
    std::atomic_store(&publish_gate, std::shared_ptr<PublishGate>{});
  }
  std::shared_ptr<PublishGate> gate;
};

struct LogProbe
{
  std::function<void()> run;
  std::atomic<bool> invoked{false}, progressed{false};
};
std::shared_ptr<LogProbe> log_probe;
void ProbeLog(
  const rcutils_log_location_t *, int severity, const char *, rcutils_time_point_value_t,
  const char *, va_list *)
{
  auto probe = std::atomic_load(&log_probe);
  if (probe && severity >= RCUTILS_LOG_SEVERITY_ERROR && !probe->invoked.exchange(true)) {
    probe->run();
  }
}
struct ScopedLogProbe
{
  explicit ScopedLogProbe(std::shared_ptr<LogProbe> probe)
  : previous(rcutils_logging_get_output_handler())
  {
    std::atomic_store(&log_probe, std::move(probe));
    rcutils_logging_set_output_handler(ProbeLog);
  }
  ~ScopedLogProbe()
  {
    rcutils_logging_set_output_handler(previous);
    std::atomic_store(&log_probe, std::shared_ptr<LogProbe>{});
  }
  rcutils_logging_output_handler_t previous;
};
}  // namespace camera_test

extern "C" rcl_ret_t rcl_publish(
  const rcl_publisher_t * publisher, const void * message,
  rmw_publisher_allocation_t * allocation)
{
  using Publish = rcl_ret_t (*)(
    const rcl_publisher_t *, const void *, rmw_publisher_allocation_t *);
  static auto real = reinterpret_cast<Publish>(dlsym(RTLD_NEXT, "rcl_publish"));
  if (!real) {std::terminate();}
  auto gate = std::atomic_load(&camera_test::publish_gate);
  if (gate && gate->topic == rcl_publisher_get_topic_name(publisher) && gate->Wait()) {
    return RCL_RET_ERROR;
  }
  return real(publisher, message, allocation);
}

namespace camera = stereo_v4l2_camera;
namespace
{
using Clock = std::chrono::steady_clock;

struct Replay
{
  std::mutex mutex;
  std::condition_variable ready;
  std::deque<std::vector<uint8_t>> packets;
  std::atomic<unsigned> opens{0};
  std::atomic<unsigned> closes{0};
  std::atomic<unsigned> sources_destroyed{0};
  std::atomic<bool> fail_open{false}, fail_read{false};
  std::atomic<int> close_error{0};
  std::atomic<int64_t> host_ns{0};
  std::atomic<unsigned> complete_frames{0};
};

class RecordedSource : public camera::UsbCaptureSource
{
public:
  explicit RecordedSource(std::shared_ptr<Replay> replay)
  : replay_(std::move(replay)) {}
  ~RecordedSource() override {++replay_->sources_destroyed;}
  void Open(const camera::UsbCameraConfig &) override
  {
    ++replay_->opens;
    if (replay_->fail_open.load()) {throw std::runtime_error("injected control timeout");}
  }
  void Close() override {++replay_->closes;}
  int64_t LastPayloadHostNs() const override {return replay_->host_ns.load();}
  int CloseError() const override {return replay_->close_error.load();}
  const std::vector<uint8_t> & ReadPayload() override
  {
    if (replay_->fail_read.load()) {throw std::runtime_error("injected device disappearance");}
    std::unique_lock<std::mutex> lock(replay_->mutex);
    replay_->ready.wait_for(
      lock, std::chrono::milliseconds(5), [this]() {
        return !replay_->packets.empty();
      });
    buffer_.clear();
    if (!replay_->packets.empty()) {
      buffer_ = std::move(replay_->packets.front());
      replay_->packets.pop_front();
    }
    lock.unlock();
    if (!buffer_.empty()) {std::this_thread::sleep_for(std::chrono::milliseconds(1));}
    if (buffer_.size() >= 12 && (buffer_[1] & 2)) {++replay_->complete_frames;}
    return buffer_;
  }

private:
  std::shared_ptr<Replay> replay_;
  std::vector<uint8_t> buffer_;
};

std::string Timestamp(int64_t us)
{
  std::ostringstream out;
  out << us / 1000000 << '.' << std::setw(6) << std::setfill('0') << us % 1000000;
  return out.str();
}

std::vector<std::vector<uint8_t>> Pack(
  unsigned fid, bool gap, bool chroma = false, bool extended = false,
  int64_t frame_period_us = 33333, bool boundary_repeat = false, bool all_duplicate = false)
{
  const int64_t pts = 1000000 + int64_t(fid) * frame_period_us + (gap ? 100000 : 0);
  std::string text = "$FID-" + std::to_string(fid) + " expTime-7813 PTS-" + Timestamp(pts) + " $";
  for (int i = 0; i < (extended ? 20 : 10); ++i) {
    const auto index = int64_t(fid - 1) * 20 + i - (fid > 1 ? 1 : 0);
    const auto sample_us = all_duplicate ? 1000000 + frame_period_us + 9 * (frame_period_us / 10) :
      (boundary_repeat ? 1066660 + index * 3333 :
      pts + i * (extended ? 1500 : frame_period_us / 10));
    text += "$" + Timestamp(sample_us) + "," +
      std::to_string(all_duplicate ? 1 : (boundary_repeat ? index : fid)) +
      ",0,0,1024,0,0,2560$\n";
  }
  std::vector<uint8_t> metadata(extended ? 2048 : 1024, 0);
  std::copy(text.begin(), text.end(), metadata.begin());
  std::vector<uint8_t> image(8 * 4 * 2, 127);
  for (unsigned i = 0; i < 32; ++i) {
    image[i * 2] = static_cast<uint8_t>(fid + i);
  }
  if (chroma) {
    for (unsigned pixel = 0; pixel < 32; pixel += 2) {
      const bool first_half = pixel % 8 < 4;
      image[pixel * 2 + 1] = first_half ? 90 : 240;
      image[pixel * 2 + 3] = first_half ? 240 : 110;
    }
  }
  std::vector<std::vector<uint8_t>> packets;
  std::size_t offset = 0, image_offset = 0;
  const std::vector<unsigned> lengths = extended ?
    std::vector<unsigned>{255, 255, 255, 255, 255, 255, 255, 255, 116} :
  std::vector<unsigned>{255, 255, 255, 255, 64};
  for (const unsigned size : lengths) {
    const bool last = size != 255;
    const auto bytes = last ? image.size() - image_offset : image.size() / lengths.size();
    std::vector<uint8_t> packet(size + bytes, 0);
    packet[0] = size;
    packet[1] = last ? 0x8e : 0x8c;
    const uint32_t uvc_pts = fid * 33;
    for (unsigned i = 0; i < 4; ++i) {
      packet[2 + i] = (uvc_pts >> (8 * i)) & 255;
    }
    std::copy_n(metadata.begin() + offset, size - 12, packet.begin() + 12);
    offset += size - 12;
    std::copy_n(image.begin() + image_offset, bytes, packet.begin() + size);
    image_offset += bytes;
    packets.push_back(std::move(packet));
  }
  return packets;
}

int64_t Ns(const builtin_interfaces::msg::Time & t)
{
  return int64_t(t.sec) * 1000000000 + t.nanosec;
}

class TransportHarness
{
public:
  explicit TransportHarness(bool local)
  : intra_process(local) {}
  bool intra_process{false};

  void VerifyPixels()
  {
    Start();
    EXPECT_FALSE(node->get_parameter("publish_left_color").as_bool());
    EXPECT_EQ(node->count_publishers("/cam0/image_color"), 0U);
    Feed(12);
    ASSERT_TRUE(Wait([this]() {return imu.size() == 120 && !left.empty();}));
    ASSERT_TRUE(Wait([this]() {return right.size() == left.size() && info.size() == left.size();}));
    ASSERT_GE(left.size(), 2U);
    EXPECT_EQ(raw_count, 12U);
    for (const auto & entry : left) {
      const auto & l = *entry.second;
      ASSERT_TRUE(right.count(entry.first));
      const auto & r = *right.at(entry.first);
      ASSERT_EQ(l.data.size(), 16U);
      ASSERT_EQ(r.data.size(), 16U);
      const auto fid = l.data[0];
      for (unsigned row = 0; row < 4; ++row) {
        for (unsigned col = 0; col < 4; ++col) {
          EXPECT_EQ(l.data[row * 4 + col], fid + row * 8 + col);
          EXPECT_EQ(r.data[row * 4 + col], fid + row * 8 + col + 4);
        }
      }
      EXPECT_EQ(Ns(info.at(entry.first)->header.stamp), entry.first);
      EXPECT_EQ(l.encoding, "mono8");
    }
    for (unsigned i = 0; i < imu.size(); ++i) {
      EXPECT_NEAR(imu[i].angular_velocity.x, (i / 10 + 1) / 8.2 * 0.017453292519943295, 1e-12);
      EXPECT_DOUBLE_EQ(imu[i].linear_acceleration.x, 9.80665);
      EXPECT_DOUBLE_EQ(imu[i].orientation_covariance[0], -1.0);
      if (i) {EXPECT_GT(Ns(imu[i].header.stamp), Ns(imu[i - 1].header.stamp));}
    }
  }

  void VerifyRateLimit()
  {
    Start(2);
    for (unsigned fid = 1; fid <= 31; ++fid) {
      FeedOne(fid);
      ASSERT_TRUE(Wait([this, fid]() {return imu.size() == fid * 10 && raw_count == fid;}));
    }
    ASSERT_TRUE(Wait([this]() {return right.size() == left.size() && left.size() == 3;}));
    unsigned index = 0;
    for (const auto & item : left) {EXPECT_EQ(item.second->data[0], 1U + index++ *15U);}
    EXPECT_EQ(imu.size(), 310U);
    ASSERT_TRUE(Wait([this]() {return diagnostics["conversion_count"] == "3";}));
    EXPECT_EQ(diagnostics["rate_limited_image_pairs"], "28");
  }

  void VerifyExtendedBatches()
  {
    Start();
    unsigned expected = 0;
    for (unsigned fid = 1; fid <= 6; ++fid) {
      const bool extended = fid % 2 == 0;
      {
        std::lock_guard<std::mutex> lock(replay->mutex);
        for (auto & packet : Pack(fid, false, false, extended)) {
          replay->packets.push_back(std::move(packet));
        }
        replay->ready.notify_one();
      }
      const unsigned count = extended ? 20 : 10;
      expected += count;
      ASSERT_TRUE(
        Wait(
          [this, fid, expected]() {
            return left.size() == fid && right.size() == fid && imu.size() == expected &&
            raw_count == fid;
          }));
      for (unsigned i = expected - count; i < expected; ++i) {
        EXPECT_NEAR(imu[i].angular_velocity.x, fid / 8.2 * 0.017453292519943295, 1e-12);
        EXPECT_DOUBLE_EQ(imu[i].linear_acceleration.x, 9.80665);
        if (i) {EXPECT_GT(Ns(imu[i].header.stamp), Ns(imu[i - 1].header.stamp));}
      }
    }
    EXPECT_EQ(imu.size(), 90U);
    EXPECT_EQ(left.rbegin()->second->data.front(), 6U);
  }

  void VerifyGap()
  {
    Start();
    Feed(6, true);
    ASSERT_TRUE(Wait([this]() {return raw_count == 6;}));
    ASSERT_TRUE(Wait([this]() {return imu.size() == 20;}));
    EXPECT_LE(left.size(), 2U);
    EXPECT_EQ(imu.size(), 20U);
    EXPECT_EQ(raw_count, 6U);
  }

  void VerifyExactDuplicateKeepsImagesAndUniqueImu()
  {
    Start(0, true, false, true, true);
    for (unsigned fid = 1; fid <= 3; ++fid) {
      {
        std::lock_guard<std::mutex> lock(replay->mutex);
        for (auto & packet : Pack(fid, false, true, true, 66660, true)) {
          replay->packets.push_back(std::move(packet));
        }
      }
      replay->ready.notify_one();
      const auto expected = fid * 20 - (fid > 1 ? 1 : 0);
      ASSERT_TRUE(
        Wait(
          [this, fid, expected]() {
            return left.size() == fid && right.size() == fid && color.size() == fid &&
            info.size() == fid && imu.size() == expected && raw_count == fid;
          }));
    }
    ASSERT_TRUE(Wait([this]() {return diagnostics["imu_duplicate_samples"] == "1";}));
    EXPECT_EQ(diagnostics["rejected_frames_or_payloads"], "0");
    EXPECT_EQ(diagnostics["imu_gap_batches"], "0");
    EXPECT_EQ(diagnostics["missing_vendor_frames"], "0");
    EXPECT_EQ(diagnostics["fusion_faulted"], "false");
    ASSERT_EQ(imu.size(), 59U);
    for (std::size_t i = 0; i < imu.size(); ++i) {
      EXPECT_NEAR(imu[i].angular_velocity.x, i / 8.2 * 0.017453292519943295, 1e-12);
      if (i) {EXPECT_EQ(Ns(imu[i].header.stamp) - Ns(imu[i - 1].header.stamp), 3333000);}
    }
    for (const auto & entry : left) {
      EXPECT_TRUE(right.count(entry.first));
      EXPECT_TRUE(color.count(entry.first));
      EXPECT_TRUE(info.count(entry.first));
    }
    // The raw text still contains both copies, even though standard IMU does not.
    const std::string repeated = "$" + Timestamp(1066660 + 19 * 3333) + ",19,0,0,1024,0,0,2560$";
    EXPECT_NE(raw_text[0].find(repeated), std::string::npos);
    EXPECT_NE(raw_text[1].find(repeated), std::string::npos);
  }

  void VerifyStopOnUsbError(bool opening)
  {
    Start(0, true, opening);
    if (!opening) {replay->fail_read.store(true);}
    ASSERT_TRUE(Wait([this]() {return replay->closes.load() > 0;}));
    EXPECT_FALSE(Wait([this]() {return replay->opens.load() > 1;}, 120));
    EXPECT_EQ(replay->opens.load(), 1U);
    EXPECT_TRUE(left.empty());
  }

  void VerifyBadImageWatchdog(bool establish_stream, bool mjpeg = false)
  {
    const char * pixel_format = mjpeg ? "MJPEG" : "YUYV";
    Start(
      0, true, false, false, true, false, 15, false,
      {{"pixel_format", pixel_format}, {"usb_startup_timeout_ms", 500},
        {"usb_idle_timeout_ms", 250}});
    if (establish_stream) {
      FeedOne(1);
      ASSERT_TRUE(
        Wait(
          [this]() {
            return left.size() == 1 && right.size() == 1 && imu.size() == 10;
          }));
    }
    const unsigned initial_frames = establish_stream ? 1 : 0;
    auto next_feed = Clock::now();
    unsigned fid = initial_frames;
    ASSERT_TRUE(
      Wait(
        [&]() {
          if (replay->closes.load()) {return true;}
          if (Clock::now() < next_feed) {return false;}
          next_feed = Clock::now() + std::chrono::milliseconds(30);
          // Keep sending syntactically complete UVC frames with valid metadata.
          // For MJPEG, the synthetic raw pixels are not an encoded image at all.
          auto packets = Pack(++fid, false);
          if (!mjpeg) {packets.back().pop_back();}
          {
            std::lock_guard<std::mutex> lock(replay->mutex);
            for (auto & packet : packets) {replay->packets.push_back(std::move(packet));}
          }
          replay->ready.notify_one();
          return false;
        }));
    ASSERT_TRUE(
      Wait(
        [&]() {
          return diagnostics["capture_connected"] == "false" &&
          diagnostics["usb_reconnect_suppressed"] == "true";
        }));
    const std::string expected = establish_stream ? "USB complete-frame idle timeout" :
      "USB startup timeout: no complete frame";
    EXPECT_NE(diagnostic_message.find(expected), std::string::npos) << diagnostic_message;
    EXPECT_GT(replay->complete_frames.load(), initial_frames + 2);
    EXPECT_GT(raw_count, initial_frames);
    EXPECT_EQ(diagnostics["received_complete_frames"], std::to_string(initial_frames));
    EXPECT_EQ(replay->opens.load(), 1U);
    EXPECT_EQ(left.size(), initial_frames);
    EXPECT_EQ(right.size(), initial_frames);
    EXPECT_EQ(imu.size(), initial_frames * 10);
  }

  void VerifyImageOnlyWithoutVendorMetadata()
  {
    Start(
      0, true, false, false, true, false, 15, false,
      {{"enable_imu", false}, {"camera_time_offset_ms", 5.0}});
    constexpr int64_t host_ns = 1700000000000000000;
    for (unsigned fid = 1; fid <= 4; ++fid) {
      const auto stamp = host_ns + fid * 66666667LL;
      replay->host_ns.store(stamp);
      // Start with standard UVC, then verify that returning vendor extensions
      // preserve the session's host clock and only real metadata is published.
      FeedOne(fid, false, 66667, fid != 3);
      ASSERT_TRUE(
        Wait(
          [&, stamp]() {
            return left.count(stamp) && right.count(stamp) && info.count(stamp);
          }));
      EXPECT_EQ(left.at(stamp)->data.at(0), fid);
      EXPECT_EQ(right.at(stamp)->data.at(0), fid + 4);
    }
    ASSERT_TRUE(Wait([this]() {return diagnostics["usb_metadata_free_frames"] == "3";}));
    ASSERT_TRUE(Wait([this]() {return raw_count == 1;}));
    EXPECT_NE(raw_text[0].find("$FID-3 "), std::string::npos);
    EXPECT_EQ(diagnostics["clock_mapping"], "host receive time; no device clock synchronization");
    EXPECT_EQ(diagnostics["received_complete_frames"], "4");
    EXPECT_EQ(diagnostics["rejected_frames_or_payloads"], "0");
    EXPECT_EQ(replay->closes.load(), 0U);
    EXPECT_TRUE(imu.empty());
  }

  void VerifyNoVendorFallbackWithImuEnabled()
  {
    Start(
      0, true, false, false, true, false, 15, false,
      {{"usb_startup_timeout_ms", 500}});
    for (unsigned fid = 1; fid <= 4; ++fid) {FeedOne(fid, false, 66667, true);}
    ASSERT_TRUE(Wait([this]() {return replay->closes.load() == 1;}));
    ASSERT_TRUE(Wait([&]() {return diagnostics["usb_reconnect_suppressed"] == "true";}));
    EXPECT_NE(diagnostic_message.find("USB startup timeout"), std::string::npos);
    EXPECT_EQ(diagnostics["received_complete_frames"], "0");
    EXPECT_EQ(diagnostics["usb_metadata_free_frames"], "0");
    EXPECT_EQ(raw_count, 0U);
    EXPECT_TRUE(left.empty());
    EXPECT_TRUE(right.empty());
    EXPECT_TRUE(imu.empty());
  }

  void VerifyDefaultReconnect()
  {
    Start(0, false, true);
    EXPECT_TRUE(Wait([this]() {return replay->opens.load() > 1;}));
  }

  void VerifyEveryFrameWakesWithoutDependingOnTheNextFrame()
  {
    Start(0, true);
    for (unsigned fid = 1; fid <= 256; ++fid) {
      FeedOne(fid);
      ASSERT_TRUE(Wait([this, fid]() {return left.size() == fid && imu.size() == fid * 10;})) <<
        "No next-frame notification is sent: fid=" << fid <<
        " left=" << left.size() << " imu=" << imu.size() << " raw=" << raw_count;
    }
  }

  void VerifyCloseFailureStopsDefaultReconnect()
  {
    Start(0, false);
    replay->close_error.store(LIBUSB_ERROR_IO);
    replay->fail_read.store(true);
    ASSERT_TRUE(Wait([this]() {return replay->closes.load() > 0;}));
    EXPECT_FALSE(Wait([this]() {return replay->opens.load() > 1;}, 150));
    EXPECT_EQ(replay->opens.load(), 1U);
  }

  void VerifyContextShutdownBeforeNodeDestruction()
  {
    // Exercise capture, grayscale, color, IMU and metadata workers before stopping.
    Start(0, true, false, true);
    FeedOne(1);
    ASSERT_TRUE(
      Wait(
        [this]() {
          return left.size() == 1 && right.size() == 1 && info.size() == 1 &&
          color.size() == 1 && imu.size() == 10 && raw_count == 1;
        }));
    ASSERT_EQ(replay->opens.load(), 1U);
    ASSERT_EQ(replay->closes.load(), 0U);
    ASSERT_EQ(replay->sources_destroyed.load(), 0U);

    // Ctrl+C invalidates the context before spin returns and destroys its node.
    const auto shutdown_started = Clock::now();
    ASSERT_TRUE(context->shutdown("simulate Ctrl+C before node destruction"));
    ASSERT_FALSE(context->is_valid());
    executor.reset();
    std::weak_ptr<rclcpp::Node> stopped_node = node;
    node.reset();
    // Destruction can return only after all of the node's joinable workers exit.
    EXPECT_TRUE(stopped_node.expired());
    EXPECT_EQ(replay->closes.load(), 1U);
    EXPECT_EQ(replay->sources_destroyed.load(), 1U);
    EXPECT_EQ(replay->opens.load(), 1U);
    EXPECT_LT(std::chrono::duration<double>(Clock::now() - shutdown_started).count(), 3.0);
  }

  void VerifyLeftColor(bool swap)
  {
    Start(0, true, false, true, true, swap);
    const auto started = Clock::now();
    sensor_msgs::msg::Image::ConstSharedPtr held;
    std::vector<uint8_t> saved;
    for (unsigned fid = 1; fid <= 45; ++fid) {
      FeedOne(fid);
      ASSERT_TRUE(Wait([this, fid]() {return left.size() == fid && imu.size() == fid * 10;})) <<
        "fid=" << fid << " left=" << left.size() << " imu=" << imu.size() <<
        " raw=" << raw_count;
      const auto deadline = started + std::chrono::microseconds(fid * 33333);
      while (Clock::now() < deadline) {
        executor->spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      if (fid == 8 && !color.empty()) {held = color.begin()->second; saved = held->data;}
    }
    ASSERT_TRUE(Wait([this]() {return right.size() == 45 && info.size() == 45;}));
    // Broad scheduling allowance, while distinguishing 15 Hz from 30 Hz and 2 Hz.
    EXPECT_GE(color.size(), 17U);
    EXPECT_LE(color.size(), 25U);
    ASSERT_TRUE(held);
    EXPECT_EQ(held->data, saved);
    EXPECT_EQ(left.size(), 45U);
    EXPECT_EQ(imu.size(), 450U);
    EXPECT_EQ(raw_count, 45U);
    for (const auto & entry : color) {
      ASSERT_TRUE(left.count(entry.first));
      ASSERT_TRUE(info.count(entry.first));
      const auto & gray = *left.at(entry.first);
      const auto & rgb = *entry.second;
      EXPECT_EQ(rgb.encoding, "bgr8");
      EXPECT_EQ(rgb.width, gray.width);
      EXPECT_EQ(rgb.height, gray.height);
      EXPECT_EQ(rgb.header.frame_id, gray.header.frame_id);
      EXPECT_EQ(rgb.step, gray.width * 3);
      ASSERT_EQ(rgb.data.size(), gray.data.size() * 3);
      for (unsigned pixel = 0; pixel < gray.data.size(); ++pixel) {
        const double y = std::max(0, int(gray.data[pixel]) - 16) * 1.164;
        const double u = (swap ? 240 : 90) - 128;
        const double v = (swap ? 110 : 240) - 128;
        EXPECT_NEAR(rgb.data[pixel * 3], std::clamp(y + 2.018 * u, 0.0, 255.0), 2);
        EXPECT_NEAR(
          rgb.data[pixel * 3 + 1],
          std::clamp(y - 0.391 * u - 0.813 * v, 0.0, 255.0), 2);
        EXPECT_NEAR(rgb.data[pixel * 3 + 2], std::clamp(y + 1.596 * v, 0.0, 255.0), 2);
      }
    }
  }

  void VerifyColorDemandAndColorOnlySubscriber()
  {
    Start(0, true, false, true, false);
    for (unsigned fid = 1; fid <= 12; ++fid) {
      FeedOne(fid);
      ASSERT_TRUE(Wait([this, fid]() {return left.size() == fid && imu.size() == fid * 10;}));
    }
    ASSERT_TRUE(Wait([this]() {return diagnostics.count("left_color_conversion_count");}));
    EXPECT_EQ(diagnostics.at("left_color_conversion_count"), "0");
    EXPECT_EQ(diagnostics.at("published_left_color_frames"), "0");
    SubscribeColor();
    ASSERT_TRUE(Wait([this]() {return color_sub->get_publisher_count() != 0;}));
    left_sub.reset();
    right_sub.reset();
    FeedOne(13);
    ASSERT_TRUE(Wait([this]() {return color.size() == 1 && imu.size() == 130;}));
    ASSERT_TRUE(Wait([this]() {return info.count(color.begin()->first);}));
    EXPECT_EQ(color.begin()->second->encoding, "bgr8");
    ASSERT_TRUE(Wait([this]() {return diagnostics["gray_conversions_skipped"] == "1";}));
    EXPECT_EQ(diagnostics["conversion_count"], "12");
    EXPECT_EQ(diagnostics["published_image_pairs"], "12");
  }

  void VerifyQueuedColorIsInvalidatedByImuFault()
  {
    Start(0, true, false, true, true, false, 1);
    FeedOne(1);
    ASSERT_TRUE(Wait([this]() {return left.size() == 1;}));
    FeedOne(2);
    ASSERT_TRUE(Wait([this]() {return left.size() == 2;}));
    ASSERT_TRUE(Wait([this]() {return !color.empty();}));
    const auto valid_colors = color.size();
    FeedOne(3, true);
    ASSERT_TRUE(Wait([this]() {return raw_count == 3;}));
    Wait([]() {return false;}, 1100);
    EXPECT_EQ(imu.size(), 20U);
    EXPECT_EQ(left.size(), 2U);
    EXPECT_EQ(color.size(), valid_colors);
    for (const auto & item : color) {EXPECT_LT(left.at(item.first)->data.front(), 3U);}
  }

  void VerifySameRateColorWithArrivalJitter(bool sync)
  {
    Start(0, true, false, true, true, false, 15, sync);
    const auto start = Clock::now();
    for (unsigned fid = 1; fid <= 31; ++fid) {
      const auto jitter = std::chrono::milliseconds(fid % 2 ? 8 : -8);
      const auto deadline = start + std::chrono::microseconds(fid * 66666) + jitter;
      while (Clock::now() < deadline) {
        executor->spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      FeedOne(fid, false, 66666);
      ASSERT_TRUE(Wait([this, fid]() {return left.size() == fid && imu.size() == fid * 10;}));
    }
    ASSERT_TRUE(Wait([this]() {return color.size() == 31 && right.size() == 31;}));
    for (const auto & item : color) {EXPECT_TRUE(left.count(item.first));}
    EXPECT_EQ(raw_count, 31U);
    ASSERT_TRUE(Wait([this]() {return diagnostics.count("usb_clock_sync");}));
    EXPECT_EQ(diagnostics.at("usb_clock_sync"), sync ? "true" : "false");
  }

  void VerifyClockFault(bool stop, bool enabled = true)
  {
    Start(
      0, stop, false, false, true, false, 15, true,
      {{"stop_on_imu_gap", false}, {"enable_imu", enabled}});
    constexpr int64_t host = 1790000000000000000LL;
    replay->host_ns.store(host);
    FeedOne(1);
    ASSERT_TRUE(
      Wait(
        [this, enabled]() {
          return left.size() == 1 && imu.size() == (enabled ? 10U : 0U);
        }));
    replay->host_ns.store(host + 733333000);
    FeedOne(2);
    ASSERT_TRUE(Wait([this]() {return raw_count == 2;}));
    ASSERT_TRUE(Wait([this]() {return diagnostics["fusion_faulted"] == "true";}));
    replay->host_ns.store(host + 766666000);
    FeedOne(3);
    if (!stop) {ASSERT_TRUE(Wait([this]() {return raw_count == 3;}));}
    Wait([]() {return false;}, 100);
    EXPECT_EQ(left.size(), 1U);
    EXPECT_EQ(imu.size(), enabled ? 10U : 0U);
    EXPECT_EQ(replay->opens.load(), 1U);
    if (stop) {EXPECT_GE(replay->closes.load(), 1U);}
  }

  void VerifyMalformedMetadata()
  {
    Start();
    auto packets = Pack(1, false);
    packets.front()[13] = 'X';
    {
      std::lock_guard<std::mutex> lock(replay->mutex);
      for (auto & packet : packets) {replay->packets.push_back(std::move(packet));}
    }
    replay->ready.notify_one();
    ASSERT_TRUE(Wait([this]() {return raw_count == 1;}));
    EXPECT_TRUE(left.empty());
    EXPECT_TRUE(imu.empty());
    EXPECT_EQ(raw_text.front().find("$XID-1"), 0U);
    FeedOne(2);
    ASSERT_TRUE(Wait([this]() {return raw_count == 2 && left.size() == 1 && imu.size() == 10;}));
  }

  void VerifyGraySameRate()
  {
    Start(15);
    for (unsigned fid = 1; fid <= 20; ++fid) {
      FeedOne(fid, false, 66656);
      ASSERT_TRUE(Wait([this, fid]() {return left.size() == fid && imu.size() == fid * 10;}));
      std::this_thread::sleep_for(std::chrono::milliseconds(fid % 2 ? 1 : 9));
    }
    EXPECT_EQ(left.size(), 20U);
  }

  void VerifyStartupOnlyParameters()
  {
    Start();
    auto result = node->set_parameters_atomically({{"image_width", 1280}});
    EXPECT_FALSE(result.successful);
    EXPECT_EQ(node->get_parameter("image_width").as_int(), 8);
    EXPECT_NE(result.reason.find("重启"), std::string::npos);
    EXPECT_FALSE(node->set_parameters_atomically({{"use_sim_time", true}}).successful);
    FeedOne(1);
    ASSERT_TRUE(Wait([this]() {return left.size() == 1;}));
    EXPECT_EQ(left.begin()->second->width, 4U);
  }

  void VerifyBlockedMetadata(bool overflow)
  {
    Start();
    camera_test::ScopedPublishGate block("/stereo_v4l2_direct_node/vendor_metadata");
    FeedOne(1);
    ASSERT_TRUE(Wait([&]() {return block.gate->entered.load();}));
    const unsigned frames = overflow ? 80 : 20;
    for (unsigned fid = 2; fid <= frames; ++fid) {
      FeedOne(fid);
      ASSERT_TRUE(Wait([&, fid]() {return imu.size() == fid * 10;}));
    }
    ASSERT_TRUE(Wait([&]() {return left.size() > 1 && diagnostics.count("fusion_faulted");}));
    EXPECT_EQ(raw_count, 0U);
    EXPECT_EQ(diagnostics["fusion_faulted"], "false");
    block.gate->Release();
    const auto expected_raw = overflow ? 65U : frames;
    ASSERT_TRUE(Wait([&]() {return raw_count == expected_raw;}));
    ASSERT_TRUE(
      Wait(
        [&]() {
          return diagnostics["published_imu_samples"] == std::to_string(frames * 10);
        }));
    EXPECT_EQ(diagnostics["telemetry_queue_overflow"], "0");
    EXPECT_EQ(diagnostics["metadata_dropped_frames"], overflow ? "15" : "0");
    EXPECT_EQ(diagnostics["fusion_faulted"], "false");
    for (unsigned index = 0; index < expected_raw; ++index) {
      EXPECT_EQ(raw_text[index].find("$FID-" + std::to_string(index + 1) + " "), 0U);
    }
    FeedOne(frames + 1);
    ASSERT_TRUE(
      Wait(
        [&]() {
          return raw_count == expected_raw + 1 && imu.size() == (frames + 1) * 10;
        }));
    for (std::size_t index = 1; index < imu.size(); ++index) {
      EXPECT_GT(Ns(imu[index].header.stamp), Ns(imu[index - 1].header.stamp));
    }
  }

  void VerifyMetadataPublishFailure()
  {
    Start();
    camera_test::ScopedPublishGate block("/stereo_v4l2_direct_node/vendor_metadata", true);
    block.gate->Release();
    Feed(3);
    ASSERT_TRUE(
      Wait(
        [&]() {
          return imu.size() == 30 && diagnostics["metadata_publish_errors"] == "3";
        }));
    EXPECT_EQ(diagnostics["metadata_dropped_frames"], "3");
    EXPECT_EQ(diagnostics["fusion_faulted"], "false");
    EXPECT_EQ(raw_count, 0U);
  }

  void VerifyIndependentImages()
  {
    Start(
      0, false, false, false, true, false, 15, false,
      {{"stop_on_imu_gap", false}, {"independent_images", true}});
    FeedOne(1);
    ASSERT_TRUE(Wait([&]() {return left.size() == 1 && imu.size() == 10;}));
    FeedOne(2, false, 33333, true);  // Standard UVC, no metadata.
    ASSERT_TRUE(Wait([&]() {return right.size() == 2 && info.size() == 2;}));
    for (unsigned fid = 3; fid <= 4; ++fid) {
      auto frames = Pack(fid, false);
      if (fid == 3) {
        frames.front()[90] = 0xff;  // Corrupt IMU text.
      } else {
        auto & payload = frames.at(1);
        payload.erase(payload.begin() + 12, payload.begin() + payload[0]);
        payload[0] = 12;  // Lost extension, complete image bytes.
      }
      {
        std::lock_guard<std::mutex> lock(replay->mutex);
        for (auto & packet : frames) {replay->packets.push_back(std::move(packet));}
        replay->ready.notify_one();
      }
      ASSERT_TRUE(
        Wait(
          [&]() {
            return left.size() == fid && right.size() == fid && info.size() == fid;
          }));
    }
    EXPECT_EQ(imu.size(), 10U);
    FeedOne(5, true);
    ASSERT_TRUE(Wait([&]() {return imu.size() == 20 && left.size() == 5;}));
    for (auto & pair : left) {
      EXPECT_EQ(right.count(pair.first), 1U);
      EXPECT_EQ(info.count(pair.first), 1U);
    }
  }

  void VerifyIndependentStall()
  {
    Start(
      0, false, false, false, true, false, 15, false,
      {{"stop_on_imu_gap", false}, {"independent_images", true}});
    camera_test::ScopedPublishGate block("/stereo_v4l2_direct_node/imu");
    FeedOne(1);
    ASSERT_TRUE(Wait([&]() {return block.gate->entered.load();}));
    for (unsigned fid = 2; fid <= 15; ++fid) {
      FeedOne(fid);
      ASSERT_TRUE(
        Wait(
          [&]() {
            return left.size() == fid && right.size() == fid && info.size() == fid;
          }));
    }
    block.gate->Release();
    ASSERT_TRUE(
      Wait(
        [&]() {
          return diagnostics["fusion_faulted"] == "false" &&
          diagnostics.count("telemetry_queue_overflow") &&
          diagnostics["telemetry_queue_overflow"] != "0";
        }));
  }

  void VerifyBlockedImuStillFaults()
  {
    Start();
    camera_test::ScopedPublishGate block("/stereo_v4l2_direct_node/imu");
    FeedOne(1);
    ASSERT_TRUE(Wait([&]() {return block.gate->entered.load();}));
    for (unsigned fid = 2; fid <= 12; ++fid) {FeedOne(fid);}
    ASSERT_TRUE(Wait([&]() {return diagnostics["fusion_faulted"] == "true" && raw_count == 12;}));
    EXPECT_NE(diagnostics["telemetry_queue_overflow"], "0");
    block.gate->Release();
    ASSERT_TRUE(Wait([&]() {return imu.size() == 1;}));
    FeedOne(13);
    ASSERT_TRUE(Wait([&]() {return raw_count == 13;}));
    EXPECT_EQ(imu.size(), 1U);  // Only the call already in progress can finish.
  }

  void VerifyDeferredFaultLog()
  {
    Start(0, false, false, false, true, false, 15, false, {{"stop_on_imu_gap", false}});
    auto probe = std::make_shared<camera_test::LogProbe>();
    // Queue more input while the log sink is executing. A capture-thread logger
    // cannot consume it until the sink returns; an executor logger can.
    probe->run = [this, weak = std::weak_ptr<camera_test::LogProbe>(probe)]() {
        for (unsigned fid = 4; fid <= 20; ++fid) {FeedOne(fid, true);}
        const auto deadline = Clock::now() + std::chrono::milliseconds(300);
        while (Clock::now() < deadline && replay->complete_frames.load() < 20) {
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        if (auto current = weak.lock()) {
          current->progressed.store(replay->complete_frames.load() == 20);
        }
      };
    camera_test::ScopedLogProbe logging(probe);
    Feed(3, true);
    ASSERT_TRUE(Wait([&]() {return probe->invoked.load() && imu.size() == 200;}, 3000));
    EXPECT_TRUE(probe->progressed.load());
    ASSERT_TRUE(Wait([&]() {return raw_count == 20;}));
  }

  void VerifyAllDuplicateFrameWaitsForPriorImu()
  {
    Start(0, false, false, false, true, false, 15, false, {{"publish_vendor_metadata", false}});
    camera_test::ScopedPublishGate block("/stereo_v4l2_direct_node/imu");
    FeedOne(1);
    ASSERT_TRUE(Wait([&]() {return block.gate->entered.load();}));
    {
      std::lock_guard<std::mutex> lock(replay->mutex);
      for (auto & packet : Pack(2, false, false, false, 33333, false, true)) {
        replay->packets.push_back(std::move(packet));
      }
      replay->ready.notify_one();
    }
    ASSERT_TRUE(Wait([&]() {return diagnostics["accepted_frames"] == "2";}));
    EXPECT_EQ(diagnostics["imu_duplicate_samples"], "10");
    EXPECT_TRUE(left.empty());
    EXPECT_TRUE(imu.empty());
    block.gate->Release();
    ASSERT_TRUE(Wait([&]() {return imu.size() == 10 && !left.empty();}));
    EXPECT_EQ(left.rbegin()->second->data[0], 2U);
  }

  void SubscribeColor()
  {
    color_sub = observer->create_subscription<sensor_msgs::msg::Image>(
      "/cam0/image_color", rclcpp::SensorDataQoS().keep_last(64),
      [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {
        color[Ns(msg->header.stamp)] = msg;
      });
  }

  void Start(
    int publish_fps = 0, bool stop_on_usb_error = false, bool opening_error = false,
    bool enable_color = false, bool subscribe_color = true, bool swap = false, int color_fps = 15,
    bool clock_sync = false, const std::vector<rclcpp::Parameter> & extra = {})
  {
    context = std::make_shared<rclcpp::Context>();
    context->init(0, nullptr);
    rclcpp::NodeOptions options;
    options.context(context).use_intra_process_comms(intra_process);
    observer = std::make_shared<rclcpp::Node>("camera_test_observer", options);
    auto qos = rclcpp::SensorDataQoS().keep_last(256);
    left_sub = observer->create_subscription<sensor_msgs::msg::Image>(
      "/cam0/image_raw", qos, [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {
        left[Ns(msg->header.stamp)] = msg;
      });
    right_sub = observer->create_subscription<sensor_msgs::msg::Image>(
      "/cam1/image_raw", qos, [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {
        right[Ns(msg->header.stamp)] = msg;
      });
    info_sub = observer->create_subscription<sensor_msgs::msg::CameraInfo>(
      "/cam0/camera_info", qos, [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
        info[Ns(msg->header.stamp)] = msg;
      });
    imu_sub = observer->create_subscription<sensor_msgs::msg::Imu>(
      "/stereo_v4l2_direct_node/imu", qos,
      [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {imu.push_back(*msg);});
    raw_sub = observer->create_subscription<std_msgs::msg::String>(
      "/stereo_v4l2_direct_node/vendor_metadata", qos,
      [this](std_msgs::msg::String::ConstSharedPtr msg) {
        ++raw_count; raw_text.push_back(msg->data);
      });
    if (enable_color && subscribe_color) {SubscribeColor();}
    {
      diagnostic_sub = observer->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
        "/stereo_v4l2_direct_node/diagnostics", qos,
        [this](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr msg) {
          for (const auto & status : msg->status) {
            diagnostic_message = status.message;
            for (const auto & value : status.values) {diagnostics[value.key] = value.value;}
          }
        });
    }
    options.parameter_overrides(
      {
        {"capture_backend", "u2sc132_usb"}, {"pixel_format", "YUYV"},
        {"image_width", 8}, {"image_height", 4}, {"framerate", 30},
        {"apply_camera_controls", false}, {"swap_left_right", swap},
        {"enable_imu", true}, {"gyro_lsb_per_deg_s", 8.2}, {"accel_lsb_per_g", 1024.0},
        {"imu_qos_depth", 256}, {"image_qos_depth", 8}, {"publish_framerate", publish_fps}});
    auto parameters = options.parameter_overrides();
    parameters.emplace_back("usb_stop_on_error", stop_on_usb_error);
    parameters.emplace_back("reconnect_delay_ms", 20);
    parameters.emplace_back("publish_left_color", enable_color);
    parameters.emplace_back("left_color_framerate", color_fps);
    parameters.emplace_back("usb_clock_sync", clock_sync);
    parameters.emplace_back("skip_unsubscribed_images", enable_color);
    parameters.insert(parameters.end(), extra.begin(), extra.end());
    options.parameter_overrides(parameters);
    replay = std::make_shared<Replay>();
    replay->fail_open.store(opening_error);
    node = camera::MakeCameraNode(options, std::make_unique<RecordedSource>(replay));
    rclcpp::ExecutorOptions executor_options;
    executor_options.context = context;
    executor = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(executor_options);
    executor->add_node(observer);
    executor->add_node(node);
    ASSERT_TRUE(
      Wait(
        [this]() {
          return left_sub->get_publisher_count() &&
          (!node->get_parameter("enable_imu").as_bool() || imu_sub->get_publisher_count()) &&
          raw_sub->get_publisher_count() && replay->opens.load() &&
          node->count_subscribers("/cam0/image_raw") &&
          node->count_subscribers("/cam1/image_raw") &&
          node->count_subscribers("/stereo_v4l2_direct_node/imu") &&
          node->count_subscribers("/stereo_v4l2_direct_node/vendor_metadata") &&
          (!color_sub || color_sub->get_publisher_count());
        }));
  }

  bool Wait(const std::function<bool()> & condition, int milliseconds = 2000)
  {
    const auto end = Clock::now() + std::chrono::milliseconds(milliseconds);
    while (Clock::now() < end) {
      executor->spin_some();
      if (condition()) {return true;}
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return false;
  }

  void Feed(unsigned frames, bool gap_after_two = false)
  {
    std::lock_guard<std::mutex> lock(replay->mutex);
    for (unsigned fid = 1; fid <= frames; ++fid) {
      for (auto & packet : Pack(fid, gap_after_two && fid > 2)) {
        replay->packets.push_back(std::move(packet));
      }
    }
    replay->ready.notify_one();
  }

  void FeedOne(
    unsigned fid, bool gap = false, int64_t frame_period_us = 33333, bool standard_uvc = false)
  {
    std::lock_guard<std::mutex> lock(replay->mutex);
    for (auto & packet : Pack(fid, gap, true, false, frame_period_us)) {
      if (standard_uvc) {
        packet.erase(packet.begin() + 12, packet.begin() + packet[0]);
        packet[0] = 12;
      }
      replay->packets.push_back(std::move(packet));
    }
    replay->ready.notify_one();
  }

  ~TransportHarness()
  {
    if (executor && node) {executor->remove_node(node);}
    node.reset();
    if (executor && observer) {executor->remove_node(observer);}
    observer.reset();
    executor.reset();
    left.clear(); right.clear(); info.clear(); color.clear();
    left_sub.reset(); right_sub.reset(); info_sub.reset(); imu_sub.reset(); raw_sub.reset();
    color_sub.reset(); diagnostic_sub.reset();
    if (context) {context->shutdown("test complete");}
  }

  std::shared_ptr<rclcpp::Context> context;
  std::shared_ptr<rclcpp::Node> node, observer;
  std::shared_ptr<Replay> replay;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr left_sub, right_sub;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr color_sub;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostic_sub;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr raw_sub;
  std::map<int64_t, sensor_msgs::msg::Image::ConstSharedPtr> left, right;
  std::map<int64_t, sensor_msgs::msg::Image::ConstSharedPtr> color;
  std::map<std::string, std::string> diagnostics;
  std::string diagnostic_message;
  std::map<int64_t, sensor_msgs::msg::CameraInfo::ConstSharedPtr> info;
  std::vector<sensor_msgs::msg::Imu> imu;
  unsigned raw_count{0};
  std::vector<std::string> raw_text;
};

}  // namespace

TEST(CameraTransport, IndependentImagesWithMissingCorruptAndGappedImu)
{
  TransportHarness harness(false);
  harness.VerifyIndependentImages();
}

TEST(CameraTransport, IndependentImagesWithBlockedImuAndOverflow)
{
  TransportHarness harness(false);
  harness.VerifyIndependentStall();
}

TEST(CameraTransport, DdsBlockedMetadataPreservesEveryImuAndRecoversRawFifo)
{
  TransportHarness harness(false);
  harness.VerifyBlockedMetadata(false);
}

TEST(CameraTransport, DdsMetadataOverflowIsCountedWithoutFaultingImu)
{
  TransportHarness harness(false);
  harness.VerifyBlockedMetadata(true);
}

TEST(CameraTransport, DdsMetadataPublishErrorDoesNotFaultImu)
{
  TransportHarness harness(false);
  harness.VerifyMetadataPublishFailure();
}

TEST(CameraTransport, DdsBlockedImuStillLatchesFusionAndStopsRemainderOfBatch)
{
  TransportHarness harness(false);
  harness.VerifyBlockedImuStillFaults();
}

TEST(CameraTransport, FaultLoggingDoesNotHoldCaptureOrDiagnosticStateLock)
{
  TransportHarness harness(false);
  harness.VerifyDeferredFaultLog();
}

TEST(CameraTransport, AllDuplicateBatchDoesNotReleaseImageAheadOfBlockedEarlierImu)
{
  TransportHarness harness(false);
  harness.VerifyAllDuplicateFrameWaitsForPriorImu();
}

TEST(CameraTransport, Dds15HzColorKeepsEverySourceFrameWithArrivalJitter)
{
  TransportHarness harness(false);
  harness.VerifySameRateColorWithArrivalJitter(false);
}

TEST(CameraTransport, IntraProcess15HzColorAndClockSyncKeepStereoAndEveryImuSample)
{
  TransportHarness harness(true);
  harness.VerifySameRateColorWithArrivalJitter(true);
}

TEST(CameraTransport, DdsPixelOwnershipStereoStampsAndEveryImuSample)
{
  TransportHarness harness(false);
  harness.VerifyPixels();
}

TEST(CameraTransport, DdsImageRateLimitKeepsAllImuAndSelectsLatestBeforeConversion)
{
  TransportHarness harness(false);
  harness.VerifyRateLimit();
}

TEST(CameraTransport, DdsMixedFirmwareLayoutsPublishEverySampleIncludingTwentieth)
{
  TransportHarness harness(false);
  harness.VerifyExtendedBatches();
}

TEST(CameraTransport, IntraProcessMixedFirmwareLayoutsPublishEverySampleIncludingTwentieth)
{
  TransportHarness harness(true);
  harness.VerifyExtendedBatches();
}

TEST(CameraTransport, DdsImuGapLatchesOutputButMetadataContinues)
{
  TransportHarness harness(false);
  harness.VerifyGap();
}

TEST(CameraTransport, DdsExactDuplicateKeepsStereoColorAndEveryUniqueImuSample)
{
  TransportHarness harness(false);
  harness.VerifyExactDuplicateKeepsImagesAndUniqueImu();
}

TEST(CameraTransport, IntraProcessExactDuplicateKeepsStereoColorAndEveryUniqueImuSample)
{
  TransportHarness harness(true);
  harness.VerifyExactDuplicateKeepsImagesAndUniqueImu();
}

TEST(CameraTransport, IntraProcessPixelOwnershipStereoStampsAndEveryImuSample)
{
  TransportHarness harness(true);
  harness.VerifyPixels();
}

TEST(CameraTransport, IntraProcessImageRateLimitKeepsAllImuAndSelectsLatestBeforeConversion)
{
  TransportHarness harness(true);
  harness.VerifyRateLimit();
}

TEST(CameraTransport, IntraProcessImuGapLatchesOutputButMetadataContinues)
{
  TransportHarness harness(true);
  harness.VerifyGap();
}

TEST(CameraTransport, VmwareModeStopsAfterControlTimeout)
{
  TransportHarness harness(false);
  harness.VerifyStopOnUsbError(true);
}

TEST(CameraTransport, VmwareModeStopsAfterDeviceDisappearance)
{
  TransportHarness harness(false);
  harness.VerifyStopOnUsbError(false);
}

TEST(CameraTransport, ShortYuyvFramesCannotExtendStartup)
{
  TransportHarness harness(false);
  harness.VerifyBadImageWatchdog(false);
}

TEST(CameraTransport, ShortYuyvFramesCannotExtendActiveCapture)
{
  TransportHarness harness(false);
  harness.VerifyBadImageWatchdog(true);
}

TEST(CameraTransport, InvalidMjpegFramesCannotExtendStartup)
{
  TransportHarness harness(false);
  harness.VerifyBadImageWatchdog(false, true);
}

TEST(CameraTransport, ImageOnlyUsesHostStampsWhenVendorMetadataIsMissing)
{
  TransportHarness harness(false);
  harness.VerifyImageOnlyWithoutVendorMetadata();
}

TEST(CameraTransport, ImuEnabledStillRequiresVendorMetadata)
{
  TransportHarness harness(false);
  harness.VerifyNoVendorFallbackWithImuEnabled();
}

TEST(CameraTransport, OriginalDefaultStillReconnectsAfterOpenFailure)
{
  TransportHarness harness(false);
  harness.VerifyDefaultReconnect();
}

TEST(CameraTransport, CloseFailureSuppressesReopenEvenWithLegacyReconnectDefault)
{
  TransportHarness harness(false);
  harness.VerifyCloseFailureStopsDefaultReconnect();
}

TEST(CameraTransport, DdsCtrlCShutdownClosesSourceAndAllowsFreshContext)
{
  std::shared_ptr<rclcpp::Context> previous_context;
  for (unsigned run = 0; run < 2; ++run) {
    SCOPED_TRACE(run);
    TransportHarness harness(false);
    harness.VerifyContextShutdownBeforeNodeDestruction();
    ASSERT_NE(harness.context, previous_context);
    if (previous_context) {EXPECT_FALSE(previous_context->is_valid());}
    previous_context = harness.context;
  }
}

TEST(CameraTransport, IntraProcessCtrlCShutdownClosesSourceAndAllowsFreshContext)
{
  std::shared_ptr<rclcpp::Context> previous_context;
  for (unsigned run = 0; run < 2; ++run) {
    SCOPED_TRACE(run);
    TransportHarness harness(true);
    harness.VerifyContextShutdownBeforeNodeDestruction();
    ASSERT_NE(harness.context, previous_context);
    if (previous_context) {EXPECT_FALSE(previous_context->is_valid());}
    previous_context = harness.context;
  }
}

TEST(CameraTransport, IntraProcessEveryFrameWakesAfterTelemetryWithoutAnotherFrame)
{
  TransportHarness harness(true);
  harness.VerifyEveryFrameWakesWithoutDependingOnTheNextFrame();
}

TEST(CameraTransport, DdsLeftColor15HzPreservesStereoImuStampsAndHeldPixels)
{
  TransportHarness harness(false);
  harness.VerifyLeftColor(false);
}

TEST(CameraTransport, IntraProcessLeftColor15HzFollowsSwapAndRetainsHeldPixels)
{
  TransportHarness harness(true);
  harness.VerifyLeftColor(true);
}

TEST(CameraTransport, DdsColorIsDemandDrivenAndWorksWithoutGraySubscribers)
{
  TransportHarness harness(false);
  harness.VerifyColorDemandAndColorOnlySubscriber();
}

TEST(CameraTransport, IntraProcessColorIsDemandDrivenAndWorksWithoutGraySubscribers)
{
  TransportHarness harness(true);
  harness.VerifyColorDemandAndColorOnlySubscriber();
}

TEST(CameraTransport, DdsFusionFaultInvalidatesQueuedColor)
{
  TransportHarness harness(false);
  harness.VerifyQueuedColorIsInvalidatedByImuFault();
}

TEST(CameraTransport, IntraProcessFusionFaultInvalidatesQueuedColor)
{
  TransportHarness harness(true);
  harness.VerifyQueuedColorIsInvalidatedByImuFault();
}

TEST(CameraTransport, InvalidColorConfigurationFailsBeforeOpeningTheSource)
{
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  for (int variant = 0; variant < 4; ++variant) {
    rclcpp::NodeOptions options;
    options.context(context).parameter_overrides(
    {
      {"capture_backend", variant == 0 ? "v4l2" : "u2sc132_usb"},
      {"pixel_format", variant <= 1 ? "MJPEG" : "YUYV"},
      {"image_width", variant == 2 ? 6 : 8}, {"image_height", 4},
      {"apply_camera_controls", false}, {"publish_left_color", true},
      {"left_color_framerate", variant == 3 ? 0 : 15}});
    auto replay = std::make_shared<Replay>();
    EXPECT_THROW(
      camera::MakeCameraNode(options, std::make_unique<RecordedSource>(replay)),
      std::invalid_argument);
    EXPECT_EQ(replay->opens.load(), 0U);
  }
  context->shutdown("invalid configuration checks complete");
}

TEST(CameraTransport, ClockDiscontinuityStopsCaptureAndNeverResumesFusion)
{
  TransportHarness harness(false);
  harness.VerifyClockFault(true);
}

TEST(CameraTransport, ClockDiscontinuityLatchesFusionWhileRawCaptureContinues)
{
  TransportHarness harness(true);
  harness.VerifyClockFault(false);
}

TEST(CameraTransport, MalformedMetadataIsArchivedAndOnlyTheBadBatchIsRejected)
{
  TransportHarness harness(false);
  harness.VerifyMalformedMetadata();
}

TEST(CameraTransport, GraySourceSelectionPreservesNominal15HzDespiteArrivalJitter)
{
  TransportHarness harness(false);
  harness.VerifyGraySameRate();
}

TEST(CameraTransport, UnsupportedHotChangesFailClearlyWithoutChangingCapture)
{
  TransportHarness harness(false);
  harness.VerifyStartupOnlyParameters();
}

TEST(CameraTransport, PureStereoClockFaultRemainsLatchedWithRawContinuation)
{
  TransportHarness harness(false);
  harness.VerifyClockFault(false, false);
}

TEST(CameraTransport, StrictCalibrationFailsBeforeAnyUsbOpen)
{
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  rclcpp::NodeOptions options;
  options.context(context).parameter_overrides(
  {
    {"capture_backend", "u2sc132_usb"}, {"apply_camera_controls", false},
    {"require_camera_calibration", true}});
  auto replay = std::make_shared<Replay>();
  EXPECT_THROW(
    camera::MakeCameraNode(options, std::make_unique<RecordedSource>(replay)),
    std::invalid_argument);
  EXPECT_EQ(replay->opens.load(), 0U);
  context->shutdown("strict calibration check complete");
}
