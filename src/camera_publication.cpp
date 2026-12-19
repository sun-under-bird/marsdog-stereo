// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
#include "camera_node_impl.hpp"

namespace stereo_v4l2_camera
{
cv::Mat StereoV4l2DirectNode::DecodeStereoMjpeg(const uint8_t * source, std::size_t source_size)
{
  try {
    cv::Mat encoded(1, static_cast<int>(source_size), CV_8UC1, const_cast<uint8_t *>(source));
    auto decoded = cv::imdecode(encoded, cv::IMREAD_GRAYSCALE);
    if (!decoded.empty() && decoded.cols == width_ && decoded.rows == height_) {return decoded;}
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 30000, "[解码] MJPEG 尺寸不匹配：%dx%d，已丢弃",
      decoded.cols, decoded.rows);
  } catch (const cv::Exception & error) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 30000, "[解码] MJPEG 解码失败：%s", error.what());
  }
  ++image_decode_failures_;
  return {};
}

std::shared_ptr<StereoV4l2DirectNode::StereoFrame> StereoV4l2DirectNode::GetStereoFrameValue(
  const uint8_t * source, std::size_t source_size,
  const builtin_interfaces::msg::Time & stamp, uint64_t generation, uint32_t stride,
  const cv::Mat & decoded_mjpeg, uint64_t mjpeg_decode_us)
{
  const auto conversion_started = SteadyClock::now();
  const int half_width = width_ / 2;
  auto frame = image_pool_->TryAcquire();
  if (!frame) {++image_pool_exhausted_; return {};}
  frame->generation = generation;
  frame->epoch = output_epoch_.load();
  frame->ready = SteadyClock::now();
  frame->has_left_color = false;
  auto & left_image = frame->left_image;
  auto & right_image = frame->right_image;
  left_image.header.stamp = stamp;
  left_image.header.frame_id = left_frame_id_;
  right_image.header.stamp = stamp;
  right_image.header.frame_id = right_frame_id_;
  for (auto * image : {&left_image, &right_image}) {
    image->height = static_cast<uint32_t>(height_);
    image->width = static_cast<uint32_t>(half_width);
    image->encoding = "mono8";
    image->is_bigendian = false;
    image->step = static_cast<uint32_t>(half_width);
    image->data.resize(static_cast<std::size_t>(half_width * height_));
  }

  if (pixel_format_fourcc_ == V4L2_PIX_FMT_MJPEG) {
    const cv::Mat decoded = decoded_mjpeg.empty() ?
      DecodeStereoMjpeg(source, source_size) : decoded_mjpeg;
    if (decoded.empty()) {return nullptr;}
    for (int row = 0; row < height_; ++row) {
      const uint8_t * decoded_row = decoded.ptr<uint8_t>(row);
      const uint8_t * first_half = decoded_row;
      const uint8_t * second_half = decoded_row + half_width;
      uint8_t * left_row =
        left_image.data.data() + static_cast<std::size_t>(row * half_width);
      uint8_t * right_row =
        right_image.data.data() + static_cast<std::size_t>(row * half_width);
      std::memcpy(left_row, swap_left_right_ ? second_half : first_half, half_width);
      std::memcpy(right_row, swap_left_right_ ? first_half : second_half, half_width);
    }
  } else {
    SplitYuyvLuma(
      source, source_size, width_, height_, stride, swap_left_right_,
      left_image.data.data(), right_image.data.data(), left_image.data.size(), rotate_180_);
    if (capture_backend_ == "v4l2" && publish_left_color_ &&
      (!skip_unsubscribed_images_ || left_color_pub_->get_subscription_count() != 0))
    {
      ConvertLeftColor(source, source_size, stride, stamp, frame->left_color);
      frame->has_left_color = true;
    }
  }

  conversion_timing_.Observe(mjpeg_decode_us + ElapsedUs(conversion_started));
  return frame;
}

bool StereoV4l2DirectNode::ExecutePublishFrame(std::shared_ptr<StereoFrame> frame)
{
  if (frame->epoch != output_epoch_.load() || !running_.load() ||
    pipeline_fault_requested_.load() || fusion_faulted_.load()) {return false;}
  const auto started = SteadyClock::now();
  left_info_.header = frame->left_image.header;
  right_info_.header = frame->right_image.header;
  if (intra_process_) {
    // Transfer image ownership to local subscribers; never recycle live pixels.
    auto left = std::make_unique<sensor_msgs::msg::Image>(std::move(frame->left_image));
    auto right = std::make_unique<sensor_msgs::msg::Image>(std::move(frame->right_image));
    if ((frame->generation & 1U) == 0U) {
      left_image_pub_->publish(std::move(left));
      right_image_pub_->publish(std::move(right));
    } else {
      right_image_pub_->publish(std::move(right));
      left_image_pub_->publish(std::move(left));
    }
    left_info_pub_->publish(std::make_unique<sensor_msgs::msg::CameraInfo>(left_info_));
    right_info_pub_->publish(std::make_unique<sensor_msgs::msg::CameraInfo>(right_info_));
  } else {
    // rcl_publish consumes the message during this call. The pool lease remains
    // live until both images are serialized; retain vector capacity afterwards.
    if ((frame->generation & 1U) == 0U) {
      left_image_pub_->publish(frame->left_image);
      right_image_pub_->publish(frame->right_image);
    } else {
      right_image_pub_->publish(frame->right_image);
      left_image_pub_->publish(frame->left_image);
    }
    left_info_pub_->publish(left_info_);
    right_info_pub_->publish(right_info_);
  }
  if (frame->has_left_color) {PublishLeftColor(frame->left_color);}
  publish_timing_.Observe(ElapsedUs(started));
  image_ready_to_publish_timing_.Observe(ElapsedUs(frame->ready));
  published_frame_count_.fetch_add(1, std::memory_order_relaxed);
  return true;
}

void StereoV4l2DirectNode::ConvertLeftColor(
  const uint8_t * source, std::size_t size, uint32_t stride,
  const builtin_interfaces::msg::Time & stamp, sensor_msgs::msg::Image & image)
{
  const auto started = SteadyClock::now();
  image.header.stamp = stamp;
  image.header.frame_id = left_frame_id_;
  image.width = static_cast<uint32_t>(width_ / 2);
  image.height = static_cast<uint32_t>(height_);
  image.encoding = "bgr8";
  image.is_bigendian = false;
  image.step = image.width * 3;
  image.data.resize(static_cast<std::size_t>(image.step) * image.height);
  ConvertYuyvLeftToBgr(
    source, size, width_, height_, stride, swap_left_right_, image.data.data(),
    image.data.size(), rotate_180_);
  left_color_conversion_timing_.Observe(ElapsedUs(started));
}

void StereoV4l2DirectNode::PublishLeftColor(sensor_msgs::msg::Image & image)
{
  const auto started = SteadyClock::now();
  if (intra_process_) {
    left_color_pub_->publish(std::make_unique<sensor_msgs::msg::Image>(std::move(image)));
  } else {
    left_color_pub_->publish(image);
  }
  left_color_publish_timing_.Observe(ElapsedUs(started));
  ++left_color_published_;
}

void StereoV4l2DirectNode::QueueLeftColor(const std::shared_ptr<PendingImageFrame> & raw)
{
  if (!publish_left_color_ || left_color_faulted_.load() ||
    left_color_pub_->get_subscription_count() == 0) {return;}
  std::lock_guard<std::mutex> lock(left_color_mutex_);
  if (raw->epoch != output_epoch_.load() || pipeline_fault_requested_.load()) {return;}
  if (latest_left_color_) {++left_color_overwrites_;}
  latest_left_color_ = raw;
  left_color_condition_.notify_one();
}

void StereoV4l2DirectNode::ExecuteLeftColorLoop()
{
  try {
    ExecuteLeftColorLoopBody();
  } catch (const std::exception & error) {
    left_color_faulted_.store(true);
    {
      std::lock_guard<std::mutex> lock(left_color_mutex_);
      latest_left_color_.reset();
    }
    RCLCPP_ERROR(get_logger(), "[故障] 左目彩色输出已停止：%s", error.what());
  }
}

void StereoV4l2DirectNode::ExecuteLeftColorLoopBody()
{
  sensor_msgs::msg::Image image;
  stereo_v4l2_camera::SourceFrameRateLimiter limiter(left_color_fps_);
  uint64_t epoch = output_epoch_.load();
  while (running_.load()) {
    std::shared_ptr<PendingImageFrame> raw;
    {
      std::unique_lock<std::mutex> lock(left_color_mutex_);
      left_color_condition_.wait(
        lock, [this]() {return !running_.load() || latest_left_color_;});
      if (!running_.load()) {return;}
      raw = std::move(latest_left_color_);
    }
    if (raw && raw->epoch == output_epoch_.load() && !pipeline_fault_requested_.load() &&
      left_color_pub_->get_subscription_count() != 0)
    {
      if (raw->epoch != epoch) {
        limiter = stereo_v4l2_camera::SourceFrameRateLimiter(left_color_fps_);
        epoch = raw->epoch;
      }
      if (!limiter.Select(rclcpp::Time(raw->stamp).nanoseconds())) {
        ++left_color_rate_limited_;
        continue;
      }
      ConvertLeftColor(raw->image.data(), raw->image.size(), raw->stride, raw->stamp, image);
      if (running_.load() && raw->epoch == output_epoch_.load() &&
        !pipeline_fault_requested_.load())
      {
        PublishLeftColor(image);
      }
    }
  }
}

uint64_t StereoV4l2DirectNode::ElapsedUs(SteadyClock::time_point since)
{
  return std::chrono::duration_cast<std::chrono::microseconds>(
    SteadyClock::now() -
    since).count();
}

void StereoV4l2DirectNode::ExecuteQueueLatestFrame(std::shared_ptr<StereoFrame> frame)
{
  {
    std::lock_guard<std::mutex> lock(frame_mutex_);
    if (latest_frame_) {++image_overwrites_;}
    latest_frame_ = std::move(frame);
  }
  frame_condition_.notify_one();
}

bool StereoV4l2DirectNode::ImageTelemetryReady(uint64_t generation) const
{
  return independent_images_ || capture_backend_ != "u2sc132_usb" ||
         telemetry_done_generation_.load() >= generation;
}

std::shared_ptr<StereoV4l2DirectNode::StereoFrame> StereoV4l2DirectNode::ExecuteConvertRawFrame(
  const std::shared_ptr<PendingImageFrame> & raw)
{
  if (raw->epoch != output_epoch_.load() || pipeline_fault_requested_.load()) {return {};}
  image_queue_timing_.Observe(ElapsedUs(raw->ready));
  auto frame = GetStereoFrameValue(
    raw->image.data(), raw->image.size(), raw->stamp, raw->generation, raw->stride);
  if (frame) {
    frame->epoch = raw->epoch;
    frame->ready = raw->ready;
  }
  return frame;
}

void StereoV4l2DirectNode::ExecutePublisherLoop()
{
  try {
    ExecutePublisherLoopBody();
  } catch (const std::exception & error) {
    if (running_.load() && rclcpp::ok(get_node_base_interface()->get_context())) {
      pipeline_fault_requested_.store(true);
      PublishUsbDiagnostics(2, error.what());
      RCLCPP_ERROR(get_logger(), "[故障] 图像发布已停止：%s", error.what());
    }
  }
}

bool StereoV4l2DirectNode::GrayDemand() const
{
  return !skip_unsubscribed_images_ || left_image_pub_->get_subscription_count() != 0 ||
         right_image_pub_->get_subscription_count() != 0;
}

bool StereoV4l2DirectNode::ImageDemand() const
{
  return GrayDemand() || left_info_pub_->get_subscription_count() != 0 ||
         right_info_pub_->get_subscription_count() != 0 ||
         (publish_left_color_ && left_color_pub_->get_subscription_count() != 0);
}

void StereoV4l2DirectNode::QueueRawFrame(std::shared_ptr<PendingImageFrame> raw)
{
  {
    std::lock_guard<std::mutex> lock(frame_mutex_);
    if (latest_raw_frame_) {++image_overwrites_;}
    latest_raw_frame_ = std::move(raw);
  }
  frame_condition_.notify_one();
}

void StereoV4l2DirectNode::ExecutePublisherLoopBody()
{
  SourceFrameRateLimiter limiter(std::max(1, publish_fps_));
  uint64_t epoch = output_epoch_.load();
  while (running_.load()) {
    std::shared_ptr<StereoFrame> frame;
    std::shared_ptr<PendingImageFrame> raw;
    {
      std::unique_lock<std::mutex> lock(frame_mutex_);
      frame_condition_.wait(
        lock, [this]() {
          return !running_.load() ||
          (latest_frame_ && ImageTelemetryReady(latest_frame_->generation)) ||
          (latest_raw_frame_ && ImageTelemetryReady(latest_raw_frame_->generation));
        });
      if (!running_.load()) {return;}
      frame = std::move(latest_frame_);
      raw = std::move(latest_raw_frame_);
    }
    const auto generation_epoch = raw ? raw->epoch : frame->epoch;
    if (generation_epoch != output_epoch_.load() || pipeline_fault_requested_.load() ||
      fusion_faulted_.load()) {continue;}
    if (epoch != generation_epoch) {
      limiter = SourceFrameRateLimiter(std::max(1, publish_fps_));
      epoch = generation_epoch;
    }
    const auto stamp = raw ? raw->stamp : frame->left_image.header.stamp;
    if (publish_fps_ && !limiter.Select(rclcpp::Time(stamp).nanoseconds())) {
      ++image_rate_limited_;
      continue;
    }
    if (raw && !GrayDemand()) {
      ++gray_conversions_skipped_;
      auto left_info = left_info_;
      auto right_info = right_info_;
      left_info.header.stamp = right_info.header.stamp = stamp;
      if (raw->epoch == output_epoch_.load() && !fusion_faulted_.load()) {
        left_info_pub_->publish(left_info);
        right_info_pub_->publish(right_info);
        QueueLeftColor(raw);
      }
      continue;
    }
    if (raw) {frame = ExecuteConvertRawFrame(raw);}
    if (frame && ExecutePublishFrame(std::move(frame)) && raw) {QueueLeftColor(raw);}
  }
}
}  // namespace stereo_v4l2_camera
