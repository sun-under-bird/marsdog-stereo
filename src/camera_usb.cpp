// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
#include "camera_node_impl.hpp"

#include <cstdio>

namespace stereo_v4l2_camera
{
namespace
{
// Stack-only observations also cover exceptions without changing capture policy.
class ScopedUsbStageTiming
{
public:
  explicit ScopedUsbStageTiming(StageTiming & timing)
  : timing_(timing), started_(std::chrono::steady_clock::now()) {}
  ~ScopedUsbStageTiming()
  {
    timing_.Observe(
      std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now() - started_).count());
  }

private:
  StageTiming & timing_;
  std::chrono::steady_clock::time_point started_;
};

int64_t AddRosTimestampOffset(int64_t source_ns, int64_t offset_ns)
{
  constexpr int64_t max_ros_ns = int64_t(std::numeric_limits<int32_t>::max()) * 1000000000LL +
    999999999LL;
  if (source_ns < 1 - offset_ns || source_ns > max_ros_ns - offset_ns) {
    throw ClockMappingError("mapped timestamp exceeds ROS Time range");
  }
  return source_ns + offset_ns;
}
}  // namespace

void StereoV4l2DirectNode::InvalidateFusionOutput(const std::string & reason)
{
  fusion_faulted_.store(true);
  vendor_timeline_.LatchFault(reason);
  PublishUsbDiagnostics(2, reason);
  ++output_epoch_;
  {
    std::lock_guard<std::mutex> lock(frame_mutex_);
    latest_frame_.reset();
    latest_raw_frame_.reset();
  }
  {
    std::lock_guard<std::mutex> lock(left_color_mutex_);
    latest_left_color_.reset();
  }
  frame_condition_.notify_all();
}

void StereoV4l2DirectNode::MarkTelemetryReady(uint64_t generation)
{
  if (!generation) {return;}
  {
    // The publisher waits with frame_mutex_. An atomic store without this lock
    // can lose the notification between its predicate check and going to sleep.
    std::lock_guard<std::mutex> lock(frame_mutex_);
    telemetry_done_generation_.store(generation);
  }
  frame_condition_.notify_one();
}

bool StereoV4l2DirectNode::QueueTelemetry(const std::shared_ptr<TelemetryBatch> & batch)
{
  // An accepted all-duplicate batch is still a FIFO completion marker: advancing
  // it here could release its image ahead of earlier IMU still being published.
  if (!enable_imu_ || batch->generation == 0) {
    MarkTelemetryReady(batch->generation);
    return true;
  }
  if (telemetry_queue_.TryPush(batch)) {return true;}
  ++telemetry_overflows_;
  pipeline_fault_requested_.store(true);
  return false;
}

void StereoV4l2DirectNode::ExecuteTelemetryLoop()
{
  std::shared_ptr<TelemetryBatch> batch;
  while (telemetry_queue_.WaitPop(batch)) {
    if (!running_.load()) {return;}
    telemetry_queue_timing_.Observe(ElapsedUs(batch->ready));
    try {
      if (batch->epoch == output_epoch_.load() && !fusion_faulted_.load() &&
        !pipeline_fault_requested_.load())
      {
        const auto started = SteadyClock::now();
        for (std::size_t i = 0; i < batch->imu_count; ++i) {
          if (batch->epoch != output_epoch_.load() || fusion_faulted_.load() ||
            pipeline_fault_requested_.load() || !running_.load()) {break;}
          imu_pub_->publish(batch->imu[i]);
          ++imu_published_samples_;
        }
        imu_publish_timing_.Observe(ElapsedUs(started));
      }
      MarkTelemetryReady(batch->generation);
    } catch (const std::exception & error) {
      if (running_.load() && rclcpp::ok(get_node_base_interface()->get_context())) {
        if (!independent_images_) {pipeline_fault_requested_.store(true);}
        PublishUsbDiagnostics(independent_images_ ? 1 : 2, error.what());
      }
    }
    batch.reset();
  }
}

void StereoV4l2DirectNode::QueueMetadata(const UsbStereoFrame & input)
{
  if (!publish_vendor_metadata_ || input.metadata_size == 0) {return;}
  // Independent leases: a blocked raw publisher cannot exhaust the IMU pool.
  auto batch = metadata_pool_->TryAcquire();
  if (!batch) {++metadata_dropped_; return;}
  batch->raw.data = RawMetadataText(input.metadata.data(), input.metadata_size);
  batch->ready = SteadyClock::now();
  if (!metadata_queue_.TryPush(std::move(batch))) {++metadata_dropped_;}
}

void StereoV4l2DirectNode::ExecuteMetadataLoop()
{
  std::shared_ptr<MetadataBatch> batch;
  while (metadata_queue_.WaitPop(batch)) {
    if (!running_.load()) {return;}
    metadata_queue_timing_.Observe(ElapsedUs(batch->ready));
    const auto started = SteadyClock::now();
    try {
      vendor_metadata_pub_->publish(batch->raw);
      ++metadata_published_;
    } catch (const std::exception & error) {
      // Raw diagnostics are optional; IMU has its own strict failure policy.
      ++metadata_publish_errors_;
      ++metadata_dropped_;
      std::lock_guard<std::mutex> lock(diagnostic_mutex_);
      metadata_last_error_ = error.what();
      pending_fault_message_ = "metadata publish failed: " + metadata_last_error_;
    }
    metadata_publish_timing_.Observe(ElapsedUs(started));
    batch.reset();
  }
}

void StereoV4l2DirectNode::UpdateUsbReceiveStats(const UsbReceiveStats & stats)
{
  usb_queue_high_water_.store(stats.queue_high_water);
  usb_queue_overflows_.store(stats.queue_overflows);
  std::lock_guard<std::mutex> lock(usb_stats_mutex_);
  usb_receive_stats_ = stats;
}

int64_t StereoV4l2DirectNode::MapRosTimestamp(
  const DeviceClockMapper & clock, int64_t device_us, int64_t offset_ns)
{
  return AddRosTimestampOffset(clock.Map(device_us), offset_ns);
}

// Keep the image clock independent of the newest IMU sample. Only the
// exposure header is needed. A missing header falls back to USB receive time.
void StereoV4l2DirectNode::ProcessIndependentYuyv(UsbStereoFrame & input)
{
  int64_t image_ns = input.first_payload_host_ns;
  bool mapped = false;
  try {
    const std::string_view raw(
      reinterpret_cast<const char *>(input.metadata.data()), input.metadata_size);
    const auto start = raw.find("PTS-");
    if (start != std::string_view::npos && start < raw.find('$', 1)) {
      const auto value = raw.substr(start + 4);
      const auto pts = ParseTimestampUs(value.substr(0, value.find_first_of(" $")));
      auto clock = vendor_clock_;
      clock.ObserveFrame(pts, pts, input.first_payload_host_ns);
      const auto stamp = MapRosTimestamp(
        clock, pts, static_cast<int64_t>(std::llround(camera_time_offset_ms_ * 1e6)));
      if (stamp > last_usb_image_ns_) {
        vendor_clock_ = clock;
        image_ns = stamp;
        mapped = true;
        clock_rate_ppm_.store(clock.RatePpm());
        clock_residual_ms_.store(clock.ResidualMs());
        clock_fit_updates_.store(clock.Updates());
        clock_fit_points_.store(clock.Points());
      }
    }
  } catch (const std::exception &) {
    // Invalid vendor header. The pixel buffer has already passed UVC validation.
  }
  if (image_ns <= last_usb_image_ns_) {image_ns = last_usb_image_ns_ + 1;}
  last_usb_image_ns_ = image_ns;
  usb_image_host_clock_.store(!mapped);
  ++usb_accepted_frames_;
  if (!ImageDemand()) {
    ++skipped_unsubscribed_images_;
  } else if (auto pending = raw_pool_->TryAcquire()) {
    pending->image.swap(input.image);
    pending->stamp = rclcpp::Time(image_ns);
    pending->stride = static_cast<uint32_t>(width_ * 2);
    pending->generation = ++frame_generation_;
    pending->epoch = output_epoch_.load();
    pending->ready = SteadyClock::now();
    QueueRawFrame(std::move(pending));
  } else {
    ++image_pool_exhausted_;
  }

  // Optional telemetry is best effort. Never revoke a queued image.
  if (!input.metadata_size) {++usb_metadata_free_frames_;}
  if (!enable_imu_ || !mapped) {return;}
  try {
    const auto metadata = ParseVendorMetadata(input.metadata.data(), input.metadata_size);
    auto batch = telemetry_pool_->TryAcquire();
    if (!batch) {++telemetry_overflows_; return;}
    batch->imu_count = 0;
    batch->epoch = output_epoch_.load();
    batch->generation = 0;
    batch->ready = SteadyClock::now();
    auto previous = last_usb_imu_ns_;
    for (const auto & sample : metadata.samples) {
      if (sample.timestamp_us <= 0 ||
        std::abs(sample.timestamp_us - metadata.timestamp_us) >
        vendor_timeline_.max_imu_frame_offset_us) {continue;}
      const auto imu_stamp_ns = MapRosTimestamp(vendor_clock_, sample.timestamp_us);
      if (imu_stamp_ns <= previous) {continue;}
      previous = imu_stamp_ns;
      auto & imu = batch->imu[batch->imu_count++];
      const auto converted = ConvertImuToSi(sample, gyro_lsb_per_deg_s_, accel_lsb_per_g_);
      imu.header.stamp = rclcpp::Time(imu_stamp_ns);
      imu.angular_velocity.x = converted.angular_velocity[0];
      imu.angular_velocity.y = converted.angular_velocity[1];
      imu.angular_velocity.z = converted.angular_velocity[2];
      imu.linear_acceleration.x = converted.linear_acceleration[0];
      imu.linear_acceleration.y = converted.linear_acceleration[1];
      imu.linear_acceleration.z = converted.linear_acceleration[2];

    }
    if (batch->imu_count) {
      if (telemetry_queue_.TryPush(batch)) {last_usb_imu_ns_ = previous;} else {
        ++telemetry_overflows_;
      }
    }
  } catch (const std::exception & error) {
    PublishUsbDiagnostics(1, error.what());
    return;
  }
  PublishUsbDiagnostics(0, "Independent YUYV images and optional IMU");
}

void StereoV4l2DirectNode::ExecuteProcessUsbFrame(
  UsbStereoFrame & input, const cv::Mat & decoded_mjpeg, uint64_t mjpeg_decode_us)
{
  if (independent_images_) {ProcessIndependentYuyv(input); return;}
  if (pipeline_fault_requested_.load() && !pipeline_fault_latched_) {
    InvalidateFusionOutput("telemetry pipeline overflow/error; restart driver and reset fusion");
    pipeline_fault_latched_ = true;
  }
  auto batch = telemetry_pool_->TryAcquire();
  if (!batch) {
    ++telemetry_overflows_;
    pipeline_fault_requested_.store(true);
    PublishUsbDiagnostics(2, "telemetry buffer pool exhausted; publishing stopped");
    return;
  }
  batch->imu_count = 0;
  batch->generation = 0;
  batch->epoch = output_epoch_.load();
  batch->ready = SteadyClock::now();

  const bool has_metadata = input.metadata_size != 0;
  const bool use_host_clock = !has_metadata || usb_image_host_clock_.load();
  VendorMetadata metadata;
  TimelineResult validity;
  // Check a copy: decoding/conversion errors must not commit output watermarks.
  auto candidate_timeline = vendor_timeline_;
  if (has_metadata) {
    try {
      metadata = ParseVendorMetadata(input.metadata.data(), input.metadata_size);
    } catch (...) {
      QueueTelemetry(batch);
      throw;
    }
    validity = candidate_timeline.Check(metadata);
    if (!validity.accepted) {
      ++usb_rejected_frames_;
      if (validity.imu_gap) {++usb_imu_gaps_;}
      if (candidate_timeline.IsFaulted() && !vendor_timeline_.IsFaulted()) {
        InvalidateFusionOutput(validity.reason);
        batch->epoch = output_epoch_.load();
      }
      PublishUsbDiagnostics(2, validity.reason);
      QueueTelemetry(batch);
      return;
    }
  }
  auto candidate_clock = vendor_clock_;
  const bool yuyv = pixel_format_fourcc_ == V4L2_PIX_FMT_YUYV;
  const auto generation = ++frame_generation_;
  int64_t stamp_ns = 0;
  builtin_interfaces::msg::Time stamp;
  std::shared_ptr<StereoFrame> decoded;
  try {
    if (use_host_clock) {
      stamp_ns = AddRosTimestampOffset(input.first_payload_host_ns, 0);
      if (stamp_ns <= last_usb_image_ns_) {
        throw std::runtime_error("USB host image timestamp did not increase");
      }
    } else {
      const auto newest = metadata.samples.empty() ? metadata.timestamp_us :
        std::max(metadata.timestamp_us, metadata.samples.back().timestamp_us);
      candidate_clock.ObserveFrame(metadata.timestamp_us, newest, input.first_payload_host_ns);
      stamp_ns = MapRosTimestamp(
        candidate_clock, metadata.timestamp_us,
        static_cast<int64_t>(std::llround(camera_time_offset_ms_ * 1000000.0)));
      if (stamp_ns <= last_usb_image_ns_) {
        throw ClockMappingError("mapped image time regressed; publishing stopped");
      }
    }
    stamp = static_cast<builtin_interfaces::msg::Time>(rclcpp::Time(stamp_ns));
    if (!yuyv) {
      decoded = GetStereoFrameValue(
        input.image.data(), input.image.size(), stamp, generation, width_ * 2,
        decoded_mjpeg, mjpeg_decode_us);
      if (!decoded) {
        throw std::runtime_error("USB image buffer unavailable");
      }
    }
    if (enable_imu_) {
      auto previous = last_usb_imu_ns_;
      for (std::size_t i = 0; i < metadata.samples.size(); ++i) {
        if (validity.imu_duplicate_mask[i]) {continue;}
        const auto & sample = metadata.samples[i];
        const auto imu_stamp_ns = MapRosTimestamp(candidate_clock, sample.timestamp_us);
        if (imu_stamp_ns <= previous ||
          imu_stamp_ns / 1000000000LL > std::numeric_limits<int32_t>::max())
        {
          batch->imu_count = 0;
          throw ClockMappingError("mapped IMU stamp exceeds ROS Time range");
        }
        previous = imu_stamp_ns;
        auto & imu = batch->imu[batch->imu_count++];
        const auto converted = ConvertImuToSi(sample, gyro_lsb_per_deg_s_, accel_lsb_per_g_);
        imu.header.stamp = rclcpp::Time(imu_stamp_ns);
        imu.angular_velocity.x = converted.angular_velocity[0];
        imu.angular_velocity.y = converted.angular_velocity[1];
        imu.angular_velocity.z = converted.angular_velocity[2];
        imu.linear_acceleration.x = converted.linear_acceleration[0];
        imu.linear_acceleration.y = converted.linear_acceleration[1];
        imu.linear_acceleration.z = converted.linear_acceleration[2];
      }
    }
  } catch (...) {
    batch->imu_count = 0;
    QueueTelemetry(batch);
    throw;
  }
  last_usb_image_ns_ = stamp_ns;
  if (batch->imu_count) {
    last_usb_imu_ns_ = rclcpp::Time(batch->imu[batch->imu_count - 1].header.stamp).nanoseconds();
  }
  if (use_host_clock) {
    // Once selected, keep the image clock stable for the rest of this USB session.
    usb_image_host_clock_.store(true);
  } else {
    vendor_clock_ = candidate_clock;
    clock_rate_ppm_.store(vendor_clock_.RatePpm());
    clock_residual_ms_.store(vendor_clock_.ResidualMs());
    clock_fit_updates_.store(vendor_clock_.Updates());
    clock_fit_points_.store(vendor_clock_.Points());
  }
  if (has_metadata) {
    vendor_timeline_ = candidate_timeline;
    usb_imu_duplicates_ += validity.imu_duplicate_samples;
    usb_missing_frames_ += validity.missing_frames;
    if (validity.imu_gap) {++usb_imu_gaps_;}
  } else {
    ++usb_metadata_free_frames_;
  }
  ++usb_accepted_frames_;
  batch->generation = generation;
  if (!QueueTelemetry(batch)) {
    InvalidateFusionOutput("telemetry pipeline overflow; restart driver and reset fusion");
    pipeline_fault_latched_ = true;
    PublishUsbDiagnostics(2, "telemetry pipeline overflow; publishing stopped");
    return;
  }
  if (yuyv) {
    if (!ImageDemand()) {
      ++skipped_unsubscribed_images_;
    } else {
      auto pending = raw_pool_->TryAcquire();
      if (pending) {
        pending->image.swap(input.image);
        pending->stamp = stamp;
        pending->stride = static_cast<uint32_t>(width_ * 2);
        pending->generation = generation;
        pending->epoch = batch->epoch;
        pending->ready = batch->ready;
        QueueRawFrame(std::move(pending));
      } else {
        ++image_pool_exhausted_;
      }
    }
  } else {
    ExecuteQueueLatestFrame(std::move(decoded));
  }
  if (use_host_clock) {
    PublishUsbDiagnostics(1, "USB images use host receive timestamps; IMU disabled");
    return;
  }
  PublishUsbDiagnostics(
    usb_imu_gaps_.load() > 0 ? 2 :
    (usb_missing_frames_.load() != 0 || usb_imu_duplicates_.load() != 0 || !enable_imu_ ? 1 : 0),
    usb_imu_gaps_.load() > 0 ? "IMU gap; debug continuation enabled, reset fusion before use" :
    (usb_imu_duplicates_.load() > 0 ?
    "exact duplicate IMU samples skipped; remaining samples and images retained" :
    (enable_imu_ ? "valid device timestamps; calibration/TF still required" :
    "images/raw metadata only; SI IMU publishing disabled")));
}

void StereoV4l2DirectNode::ExecuteUsbCaptureLoop()
{
  auto & camera = *usb_source_;
  while (running_.load()) {
    std::string capture_error;
    try {
      stereo_v4l2_camera::UsbCameraConfig config;
      config.serial = usb_serial_;
      config.transfer_count = static_cast<unsigned>(usb_transfer_count_);
      config.queue_capacity = static_cast<unsigned>(usb_queue_capacity_);
      config.width = width_;
      config.height = height_;
      config.fps = fps_;
      config.mjpeg = pixel_format_fourcc_ == V4L2_PIX_FMT_MJPEG;
      config.require_usb3 = usb_require_usb3_;
      config.shutdown_timeout_ms = usb_shutdown_timeout_ms_;
      if (usb_trace_lifecycle_) {
        const auto logger = get_logger();
        const auto context = get_node_base_interface()->get_context();
        config.trace = [logger, context](const std::string & phase, int result) {
            const auto us = std::chrono::duration_cast<std::chrono::microseconds>(
              SteadyClock::now().time_since_epoch()).count();
            // Ctrl+C invalidates the ROS context before the node destructor
            // closes USB. Keep cleanup evidence visible after logging shutdown.
            if (!rclcpp::ok(context)) {
              std::fprintf(
                stderr, "[INFO] [USB 生命周期] 阶段=%s，结果=%d，单调时钟微秒=%ld\n",
                phase.c_str(), result, static_cast<long>(us));
              return;
            }
            RCLCPP_INFO(
              logger, "[USB 生命周期] 阶段=%s，结果=%d，单调时钟微秒=%ld",
              phase.c_str(), result, static_cast<long>(us));
          };
      }
      ++capture_open_attempts_;
      camera.Open(config);
      usb_actual_product_.store(camera.ProductId());
      capture_connected_.store(true);
      usb_image_host_clock_.store(false);
      VendorPayloadAssembler assembler(kMaxUsbImageBytes, !enable_imu_, independent_images_);
      const auto incomplete_before_session = usb_incomplete_frames_.load();
      const bool yuyv = pixel_format_fourcc_ == V4L2_PIX_FMT_YUYV;
      const auto yuyv_image_bytes = static_cast<std::size_t>(width_) * height_ * 2;
      if (yuyv) {assembler.ReserveImageBytes(yuyv_image_bytes);}
      stereo_v4l2_camera::UsbStreamWatchdog watchdog(
        SteadyClock::now(), usb_startup_timeout_ms_, usb_idle_timeout_ms_);
      bool first_payload = true;
      bool first_frame = true;
      SteadyClock::time_point last_read_return{};
      RCLCPP_INFO(
        get_logger(), "[采集] 原生 USB 已打开：%dx%d %s；退出时按既有流程释放视频接口",
        width_, height_, pixel_format_name_.c_str());
      while (running_.load()) {
        const auto read_started = SteadyClock::now();
        const auto observe_read = [&]() {
            // Save the actual return/throw time before acquiring timing locks.
            const auto returned = SteadyClock::now();
            const auto previous_return = last_read_return;
            last_read_return = returned;
            usb_payload_read_timing_.Observe(
              std::chrono::duration_cast<std::chrono::microseconds>(
                returned - read_started).count());
            if (previous_return != SteadyClock::time_point{}) {
              usb_consumer_work_gap_timing_.Observe(
                std::chrono::duration_cast<std::chrono::microseconds>(
                  read_started - previous_return).count());
            }
          };
        const auto & payload = [&]() -> const std::vector<uint8_t> & {
            try {
              const auto & result = camera.ReadPayload();
              observe_read();
              return result;
            } catch (...) {
              observe_read();
              throw;
            }
          }();
        if (!running_.load()) {break;}
        const auto now = SteadyClock::now();
        if (payload.empty()) {
          if (const auto * reason = watchdog.Failure(now)) {throw std::runtime_error(reason);}
          continue;
        }
        watchdog.Payload(now);
        if (first_payload && usb_trace_lifecycle_) {
          RCLCPP_INFO(get_logger(), "[采集] 收到首个 USB 数据包");
        }
        first_payload = false;
        try {
          const auto received_ns = camera.LastPayloadHostNs();
          const auto host_ns = received_ns > 0 ? received_ns : get_clock()->now().nanoseconds();
          auto frame = [&]() {
              ScopedUsbStageTiming timing(usb_assembler_feed_timing_);
              return assembler.Feed(payload.data(), payload.size(), host_ns);
            }();
          usb_incomplete_frames_.store(
            incomplete_before_session +
            assembler.IncompleteFrameCount());
          if (frame) {
            ScopedUsbStageTiming timing(usb_frame_process_timing_);
            QueueMetadata(*frame);
            cv::Mat decoded_mjpeg;
            uint64_t mjpeg_decode_us = 0;
            const char * image_error = nullptr;
            if (yuyv) {
              if (frame->image.size() != yuyv_image_bytes) {
                image_error = "incomplete USB YUYV image";
              }
            } else {
              const auto decode_started = SteadyClock::now();
              decoded_mjpeg = DecodeStereoMjpeg(frame->image.data(), frame->image.size());
              mjpeg_decode_us = ElapsedUs(decode_started);
              if (decoded_mjpeg.empty()) {image_error = "USB image decoding failed";}
            }
            if (image_error) {
              ++usb_rejected_frames_;
              PublishUsbDiagnostics(2, image_error);
            } else {
              // Refresh receipt for valid pixels even if fusion or publishing rejects the batch.
              watchdog.Frame(now);
              if (first_frame && usb_trace_lifecycle_) {
                RCLCPP_INFO(get_logger(), "[采集] 收到首个完整图像帧");
              }
              first_frame = false;
              UsbReceiveStats receive_stats;
              if (camera.TryReceiveStats(receive_stats)) {
                UpdateUsbReceiveStats(receive_stats);
              } else {
                ++usb_stats_snapshot_skipped_;
              }
              usb_actual_product_.store(camera.ProductId());
              ++usb_received_frames_;
              if (last_complete_frame_ != SteadyClock::time_point{}) {
                receive_interval_timing_.Observe(ElapsedUs(last_complete_frame_));
              }
              last_complete_frame_ = SteadyClock::now();
              ExecuteProcessUsbFrame(*frame, decoded_mjpeg, mjpeg_decode_us);
            }
            assembler.RecycleImageBuffer(std::move(frame->image));
          }
        } catch (const ClockMappingError & error) {
          ++usb_rejected_frames_;
          InvalidateFusionOutput(error.what());
          PublishUsbDiagnostics(2, error.what());
          if (usb_stop_on_error_) {throw;}
        } catch (const std::exception & error) {
          usb_incomplete_frames_.store(
            incomplete_before_session +
            assembler.IncompleteFrameCount());
          ++usb_rejected_frames_;
          PublishUsbDiagnostics(2, error.what());
        }
        if (const auto * reason = watchdog.Failure(SteadyClock::now())) {
          throw std::runtime_error(reason);
        }
      }
    } catch (const std::exception & error) {
      capture_error = error.what();
      RCLCPP_ERROR(get_logger(), "[故障] USB 采集失败：%s", DiagnosticTextZh(capture_error).c_str());
      UsbReceiveStats receive_stats;
      if (camera.TryReceiveStats(receive_stats)) {
        UpdateUsbReceiveStats(receive_stats);
      } else {
        ++usb_stats_snapshot_skipped_;
      }
      PublishUsbDiagnostics(2, error.what());
      if (enable_imu_ && vendor_timeline_.HasPublishedData()) {
        InvalidateFusionOutput("USB disconnected; restart driver and reset fusion");
      }
    }
    capture_connected_.store(false);
    camera.Close();
    const auto close_report = camera.CloseReport();
    if (camera.CloseError() < 0) {
      const std::string message = capture_error +
        (capture_error.empty() ? "" : "; ") + "USB close failed: " +
        libusb_error_name(camera.CloseError()) +
        (close_report.quarantined ? "; session quarantined, exit process" : "");
      const auto cancel = close_report.receiver_stats_available ?
        std::to_string(close_report.cancel_error) : "未知";
      const auto pending = close_report.receiver_stats_available ?
        std::to_string(close_report.pending_transfers) : "未知";
      RCLCPP_ERROR(
        get_logger(), "[退出] USB 关闭异常：%s（取消=%s，端点=%d，释放=%d，待回调=%s）",
        message.c_str(), cancel.c_str(), close_report.endpoint_error,
        close_report.release_error, pending.c_str());
      usb_reconnect_suppressed_.store(true);
      InvalidateFusionOutput(message);
      PublishUsbDiagnostics(2, message);
      return;
    }
    if (!capture_error.empty() && usb_stop_on_error_) {
      usb_reconnect_suppressed_.store(true);
      InvalidateFusionOutput(
        "USB error: automatic reconnect disabled; inspect device and restart");
      PublishUsbDiagnostics(2, capture_error + "; automatic reconnect disabled");
      return;
    }
    if (!enable_imu_ && !fusion_faulted_.load()) {
      vendor_timeline_.Reset();
      vendor_clock_ = stereo_v4l2_camera::DeviceClockMapper(usb_clock_sync_);
      last_usb_image_ns_ = last_usb_imu_ns_ = 0;
    }
    for (int delay = 0; running_.load() && delay < reconnect_delay_ms_; delay += 50) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  }
}
}  // namespace stereo_v4l2_camera
