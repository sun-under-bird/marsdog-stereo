// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
// Synthetic syscalls and real ROS transport. This file cannot open a camera.
#include <gtest/gtest.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <atomic>
#include <deque>
#include <map>
#include <mutex>
#include <thread>

#include "stereo_v4l2_camera/camera_node.hpp"

namespace camera = stereo_v4l2_camera;
namespace
{
class MemoryV4l2 : public camera::V4l2Api
{
public:
  struct Frame {std::vector<uint8_t> bytes; uint32_t flags{0};};
  std::mutex mutex;
  std::deque<Frame> frames;
  std::vector<uint8_t> memory[2]{std::vector<uint8_t>(4096), std::vector<uint8_t>(4096)};
  std::map<uint32_t, int> controls;
  std::atomic<unsigned> opens{0}, closes{0}, returned{0}, streamoffs{0};
  std::atomic<int> exposure{0}, poll_fault{-1}, streamoff_error{0};
  std::atomic<bool> fail{false};
  uint32_t sequence{0};

  int Open(const std::string &) override {++opens; return 42;}
  int Close(int) override {++closes; return 0;}
  void * Map(int, std::size_t, uint32_t offset) override {return memory[offset].data();}
  int Unmap(void *, std::size_t) override {return 0;}
  int Poll(pollfd * descriptor, int) override
  {
    if (fail.load()) {throw std::runtime_error("synthetic poll failure");}
    const int fault = poll_fault.load();
    if (fault >= 0) {
      descriptor->revents = static_cast<short>(fault);
      return fault != 0;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    descriptor->revents = POLLIN;
    return 1;
  }
  int Ioctl(int, unsigned long request, void * argument) override
  {
    switch (request) {
      case VIDIOC_QUERYCAP: {
          auto * value = static_cast<v4l2_capability *>(argument);
          value->capabilities = V4L2_CAP_DEVICE_CAPS;
          value->device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING;
          return 0;
        }
      case VIDIOC_S_FMT:
        static_cast<v4l2_format *>(argument)->fmt.pix.bytesperline = 20;
        return 0;
      case VIDIOC_S_PARM: return 0;
      case VIDIOC_REQBUFS:
        static_cast<v4l2_requestbuffers *>(argument)->count = 2;
        return 0;
      case VIDIOC_QUERYBUF: {
          auto * value = static_cast<v4l2_buffer *>(argument);
          value->length = 4096;
          value->m.offset = value->index;
          return 0;
        }
      case VIDIOC_QBUF: {
          auto * value = static_cast<v4l2_buffer *>(argument);
          // Real kernel owns this memory again, and may overwrite it immediately.
          std::fill(memory[value->index].begin(), memory[value->index].end(), 0xab);
          ++returned;
          return 0;
        }
      case VIDIOC_DQBUF: {
          std::lock_guard<std::mutex> lock(mutex);
          if (frames.empty()) {errno = EAGAIN; return -1;}
          const auto frame = std::move(frames.front());
          frames.pop_front();
          std::copy(frame.bytes.begin(), frame.bytes.end(), memory[0].begin());
          auto * value = static_cast<v4l2_buffer *>(argument);
          value->index = 0;
          value->bytesused = frame.bytes.size();
          value->sequence = ++sequence;
          value->flags = frame.flags;
          return 0;
        }
      case VIDIOC_QUERYCTRL: {
          auto * value = static_cast<v4l2_queryctrl *>(argument);
          value->minimum = value->id == V4L2_CID_EXPOSURE_ABSOLUTE ? 10 : 0;
          value->maximum = value->id == V4L2_CID_EXPOSURE_ABSOLUTE ? 1000 : 10000;
          value->step = value->id == V4L2_CID_EXPOSURE_ABSOLUTE ? 10 : 1;
          return 0;
        }
      case VIDIOC_S_CTRL: {
          auto * value = static_cast<v4l2_control *>(argument);
          controls[value->id] = value->value;
          if (value->id == V4L2_CID_EXPOSURE_ABSOLUTE) {exposure.store(value->value);}
          return 0;
        }
      case VIDIOC_G_CTRL: {
          auto * value = static_cast<v4l2_control *>(argument);
          value->value = controls[value->id];
          return 0;
        }
      case VIDIOC_STREAMON: return 0;
      case VIDIOC_STREAMOFF:
        ++streamoffs;
        if (const int error = streamoff_error.load()) {errno = error; return -1;}
        return 0;
      default: ADD_FAILURE() << "unexpected ioctl " << request; return -1;
    }
  }
  void Feed(std::vector<uint8_t> bytes, uint32_t flags = 0)
  {
    std::lock_guard<std::mutex> lock(mutex);
    frames.push_back({std::move(bytes), flags});
  }
};

struct V4l2Harness
{
  explicit V4l2Harness(bool mjpeg = false, bool ae = false, bool triplet = false)
  {
    context = std::make_shared<rclcpp::Context>();
    context->init(0, nullptr);
    rclcpp::NodeOptions options;
    options.context(context);
    observer = std::make_shared<rclcpp::Node>("v4l2_observer", options);
    left_sub = observer->create_subscription<sensor_msgs::msg::Image>(
      "/cam0/image_raw", rclcpp::SensorDataQoS().keep_last(64),
      [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {left.push_back(msg);});
    right_sub = observer->create_subscription<sensor_msgs::msg::Image>(
      "/cam1/image_raw", rclcpp::SensorDataQoS().keep_last(64),
      [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {right.push_back(msg);});
    info_sub = observer->create_subscription<sensor_msgs::msg::CameraInfo>(
      "/cam0/camera_info", rclcpp::SensorDataQoS().keep_last(64),
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {info.push_back(msg);});
    if (triplet) {
      color_sub = observer->create_subscription<sensor_msgs::msg::Image>(
        "/cam0/image_color", rclcpp::SensorDataQoS().keep_last(64),
        [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {color.push_back(msg);});
    }
    options.parameter_overrides(
      {
        {"capture_backend", "v4l2"}, {"pixel_format", mjpeg ? "MJPEG" : "YUYV"},
        {"image_width", 8}, {"image_height", 4}, {"usb_stop_on_error", true},
        {"apply_camera_controls", ae}, {"software_auto_exposure", ae},
        {"publish_left_color", triplet}, {"rotate_180", triplet},
        {"skip_unsubscribed_images", triplet},
        {"software_auto_exposure_update_interval", 1}, {"exposure_time_absolute", 100}});
    api = std::make_shared<MemoryV4l2>();
    node = camera::MakeV4l2CameraNode(options, api);
    rclcpp::ExecutorOptions executor_options;
    executor_options.context = context;
    executor = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(executor_options);
    executor->add_node(observer);
    executor->add_node(node);
  }
  ~V4l2Harness()
  {
    executor->remove_node(node);
    node.reset();
    executor.reset();
    observer.reset();
    context->shutdown("synthetic V4L2 checks complete");
  }
  bool Wait(const std::function<bool()> & predicate)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < deadline) {
      executor->spin_some();
      if (predicate()) {return true;}
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return false;
  }
  bool Ready()
  {
    return Wait(
      [this]() {
        return api->returned >= 2 && left_sub->get_publisher_count() &&
        right_sub->get_publisher_count() && info_sub->get_publisher_count() &&
        (!color_sub || color_sub->get_publisher_count());
      });
  }
  std::shared_ptr<rclcpp::Context> context;
  std::shared_ptr<rclcpp::Node> observer, node;
  std::shared_ptr<MemoryV4l2> api;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr left_sub, right_sub, color_sub;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
  std::vector<sensor_msgs::msg::Image::ConstSharedPtr> left, right, color;
  std::vector<sensor_msgs::msg::CameraInfo::ConstSharedPtr> info;
};
}  // namespace

TEST(V4l2Transport, ErrorFrameReturnsBufferAndValidPaddedPixelsSurviveImmediateKernelReuse)
{
  V4l2Harness test;
  ASSERT_TRUE(test.Ready());
  std::vector<uint8_t> bytes(80, 42);
  for (unsigned row = 0; row < 4; ++row) {
    for (unsigned col = 0; col < 8; ++col) {
      bytes[row * 20 + col * 2] = row * 8 + col;
    }
  }
  test.api->Feed(bytes, V4L2_BUF_FLAG_ERROR);
  ASSERT_TRUE(test.Wait([&test]() {return test.api->returned == 3;}));
  EXPECT_TRUE(test.left.empty());
  test.api->Feed(bytes);
  ASSERT_TRUE(
    test.Wait(
      [&test]() {
        return test.left.size() == 1 && test.right.size() == 1 &&
        test.info.size() == 1;
      }));
  for (unsigned row = 0; row < 4; ++row) {
    for (unsigned col = 0; col < 4; ++col) {
      EXPECT_EQ(test.left[0]->data[row * 4 + col], row * 8 + col + 4);
      EXPECT_EQ(test.right[0]->data[row * 4 + col], row * 8 + col);
    }
  }
  EXPECT_EQ(test.left[0]->header.stamp, test.right[0]->header.stamp);
  EXPECT_EQ(test.left[0]->header.stamp, test.info[0]->header.stamp);
  EXPECT_EQ(test.info[0]->k[0], 0);
}

TEST(V4l2Transport, RotatedTripletsKeepEachTimestampAndChromaAcrossImmediateBufferReuse)
{
  V4l2Harness test(false, false, true);
  ASSERT_TRUE(test.Ready());
  std::vector<uint8_t> bytes(80, 253);
  for (unsigned n = 0; n < 6; ++n) {
    for (unsigned row = 0; row < 4; ++row) {
      for (unsigned col = 0; col < 8; ++col) {
        const auto index = row * 20 + col * 2;
        bytes[index] = 40 + row * 32 + col * 3 + n;
        bytes[index + 1] = col % 2 ? 190 : 80;
      }
    }
    test.api->Feed(bytes);
    ASSERT_TRUE(
      test.Wait(
        [&test, n]() {
          return test.left.size() > n && test.right.size() > n &&
          test.info.size() > n && test.color.size() > n;
        }));
    const auto & color = *test.color[n];
    EXPECT_EQ(color.header, test.left[n]->header);
    EXPECT_EQ(color.header.stamp, test.right[n]->header.stamp);
    EXPECT_EQ(color.header, test.info[n]->header);
    EXPECT_EQ(color.encoding, "bgr8");
    EXPECT_EQ(color.step, 12U);
    EXPECT_EQ(test.left[n]->encoding, "mono8");
    EXPECT_EQ(test.right[n]->encoding, "mono8");
    cv::Mat full;
    cv::cvtColor(cv::Mat(4, 8, CV_8UC2, bytes.data(), 20), full, cv::COLOR_YUV2BGR_YUY2);
    ASSERT_EQ(color.data.size(), 48U);
    for (unsigned i = 0; i < 16; ++i) {
      const auto row = 3 - i / 4;
      const auto col = 3 - i % 4;
      EXPECT_EQ(test.left[n]->data[i], bytes[row * 20 + 2 * (col + 4)]);
      EXPECT_EQ(test.right[n]->data[i], bytes[row * 20 + 2 * col]);
      for (unsigned c = 0; c < 3; ++c) {
        EXPECT_EQ(color.data[i * 3 + c], full.at<cv::Vec3b>(row, col + 4)[c]);
      }
    }
  }
  EXPECT_EQ(test.api->returned.load(), 8U);
}

TEST(V4l2Transport, MjpegDecodesOwnedBytesAfterReturningKernelBuffer)
{
  V4l2Harness test(true);
  ASSERT_TRUE(test.Ready());
  cv::Mat image(4, 8, CV_8UC1, cv::Scalar(77));
  std::vector<uint8_t> bytes;
  ASSERT_TRUE(cv::imencode(".jpg", image, bytes));
  test.api->Feed({1, 2, 3, 4});
  ASSERT_TRUE(test.Wait([&test]() {return test.api->returned == 3;}));
  EXPECT_TRUE(test.left.empty());
  test.api->Feed(bytes);
  ASSERT_TRUE(test.Wait([&test]() {return test.left.size() == 1 && test.right.size() == 1;}));
  EXPECT_EQ(test.api->returned.load(), 4U);
  EXPECT_EQ(test.left[0]->data, std::vector<uint8_t>(16, 77));
  EXPECT_EQ(test.right[0]->data, std::vector<uint8_t>(16, 77));
}

TEST(V4l2Transport, AutoExposureAdvancesOnActualHardwareStep)
{
  V4l2Harness test(false, true);
  ASSERT_TRUE(test.Ready());
  ASSERT_EQ(test.api->exposure.load(), 100);
  test.api->Feed(std::vector<uint8_t>(80, 70));
  ASSERT_TRUE(test.Wait([&test]() {return test.left.size() == 1;}));
  EXPECT_EQ(test.api->exposure.load(), 110);
}

TEST(V4l2Transport, UnexpectedCaptureExceptionStopsAndReleasesResources)
{
  V4l2Harness test;
  ASSERT_TRUE(test.Ready());
  test.api->fail.store(true);
  ASSERT_TRUE(test.Wait([&test]() {return test.api->closes.load() == 1;}));
  EXPECT_EQ(test.api->streamoffs.load(), 1U);
  EXPECT_EQ(test.api->opens.load(), 1U);
}

TEST(V4l2Transport, PollDiagnosticsDistinguishTimeoutFromDeviceFlagsAndRecordStreamoff)
{
  for (const int events : {0, POLLERR | POLLHUP}) {
    SCOPED_TRACE(events);
    V4l2Harness test;
    ASSERT_TRUE(test.Ready());
    testing::internal::CaptureStdout();
    testing::internal::CaptureStderr();
    test.api->streamoff_error.store(events == 0 ? 0 : EIO);
    test.api->poll_fault.store(events);
    const bool closed = test.Wait([&test]() {return test.api->closes.load() == 1;});
    const auto stderr_text = testing::internal::GetCapturedStderr();
    const auto stdout_text = testing::internal::GetCapturedStdout();
    const auto output = stderr_text + stdout_text;
    ASSERT_TRUE(closed) << output;
    EXPECT_EQ(test.api->streamoffs.load(), 1U);
    EXPECT_EQ(test.api->opens.load(), 1U);
    EXPECT_NE(output.find("VIDIOC_STREAMOFF 开始"), std::string::npos) << output;
    if (events == 0) {
      EXPECT_NE(output.find("V4L2 poll 超时：1000 ms"), std::string::npos) << output;
      EXPECT_NE(output.find("VIDIOC_STREAMOFF 结束：返回=0，errno=0"), std::string::npos) << output;
    } else {
      EXPECT_NE(
        output.find("revents=0x0018（POLLERR=1，POLLHUP=1，POLLNVAL=0）"),
        std::string::npos) << output;
      EXPECT_NE(output.find("VIDIOC_STREAMOFF 结束：返回=-1，errno=5"), std::string::npos) << output;
    }
  }
}
