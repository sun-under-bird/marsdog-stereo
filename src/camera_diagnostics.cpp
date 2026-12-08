// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
#include "camera_node_impl.hpp"

namespace stereo_v4l2_camera
{
void StereoV4l2DirectNode::PublishUsbDiagnostics(uint8_t level, const std::string & message)
{
  // Capture/worker threads only update state; ROS diagnostics run on the executor.
  std::lock_guard<std::mutex> lock(diagnostic_mutex_);
  diagnostic_level_ = level;
  diagnostic_message_ = message;
  // Preserve a transient error even if the next frame restores the status.
  // Coalesce to one pending message; logging must never hold the capture lock.
  if (level >= 2) {pending_fault_message_ = message;}
}

void StereoV4l2DirectNode::ExecutePublishUsbDiagnostics()
{
  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = get_clock()->now();
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = std::string(get_fully_qualified_name()) + "/camera_imu";
  status.hardware_id = std::string("U2SC132:414c:") +
    (usb_actual_product_.load() == 0x6573 ? "6573:" : "6572:") + usb_serial_;
  if (capture_backend_ == "v4l2") {status.hardware_id = device_;}
  std::string fault_message;
  std::string metadata_error;
  {
    std::lock_guard<std::mutex> lock(diagnostic_mutex_);
    status.level = diagnostic_level_;
    status.message = diagnostic_message_;
    fault_message.swap(pending_fault_message_);
    metadata_error = metadata_last_error_;
  }
  if (!fault_message.empty() && fault_log_gate_.ShouldLog(SteadyClock::now())) {
    RCLCPP_ERROR(
      get_logger(), "[故障] %s；后续累计情况见状态摘要",
      DiagnosticTextZh(fault_message).c_str());
  }
  const auto add = [&status](const std::string & key, const std::string & value) {
      diagnostic_msgs::msg::KeyValue pair;
      pair.key = key;
      pair.value = value;
      status.values.push_back(std::move(pair));
    };
  add("accepted_frames", std::to_string(usb_accepted_frames_.load()));
  add("rejected_frames_or_payloads", std::to_string(usb_rejected_frames_.load()));
  add("missing_vendor_frames", std::to_string(usb_missing_frames_.load()));
  add("imu_gap_batches", std::to_string(usb_imu_gaps_.load()));
  add("imu_duplicate_samples", std::to_string(usb_imu_duplicates_.load()));
  add("imu_si_enabled", enable_imu_ ? "true" : "false");
  add("stop_on_imu_gap", stop_on_imu_gap_ ? "true" : "false");
  add(
    "clock_mapping", usb_image_host_clock_.load() ?
    "host receive time; no device clock synchronization" :
    (usb_clock_sync_ ? "shared rate/offset correction; absolute delay uncalibrated" :
    "fixed offset anchored to first USB payload; absolute delay uncalibrated"));
  add("usb_metadata_free_frames", std::to_string(usb_metadata_free_frames_.load()));
  add("usb_clock_sync", usb_clock_sync_ ? "true" : "false");
  add("clock_rate_ppm", std::to_string(clock_rate_ppm_.load()));
  add("clock_observation_residual_ms", std::to_string(clock_residual_ms_.load()));
  add("clock_fit_updates", std::to_string(clock_fit_updates_.load()));
  add("clock_fit_points", std::to_string(clock_fit_points_.load()));
  const auto now = SteadyClock::now();
  const double seconds = std::chrono::duration<double>(now - last_rate_report_).count();
  const auto received = capture_backend_ == "u2sc132_usb" ?
    usb_received_frames_.load() : v4l2_received_frames_.load();
  const auto published = published_frame_count_.load();
  const double receive_fps = (received - last_rate_received_) / seconds;
  const double publish_fps = (published - last_rate_published_) / seconds;
  add("receive_fps", std::to_string(receive_fps));
  add("publish_fps", std::to_string((published - last_rate_published_) / seconds));
  last_rate_report_ = now;
  last_rate_received_ = received;
  last_rate_published_ = published;
  add("usb_transfer_count", std::to_string(usb_transfer_count_));
  add("usb_queue_capacity", std::to_string(usb_queue_capacity_));
  add("usb_stop_on_error", usb_stop_on_error_ ? "true" : "false");
  add("usb_reconnect_suppressed", usb_reconnect_suppressed_.load() ? "true" : "false");
  add("usb_queue_high_water", std::to_string(usb_queue_high_water_.load()));
  add("usb_queue_overflows", std::to_string(usb_queue_overflows_.load()));
  add("usb_stats_snapshot_skipped", std::to_string(usb_stats_snapshot_skipped_.load()));
  UsbReceiveStats usb_stats;
  {
    std::lock_guard<std::mutex> lock(usb_stats_mutex_);
    usb_stats = usb_receive_stats_;
  }
  add("usb_payload_buffer_size", std::to_string(usb_stats.payload_buffer_size));
  add("usb_queue_size", std::to_string(usb_stats.queue_size));
  add("usb_received_payloads", std::to_string(usb_stats.payloads));
  add("usb_received_bytes", std::to_string(usb_stats.bytes));
  add("usb_event_loop_gap_max_us", std::to_string(usb_stats.event_loop_gap_max_us));
  add("usb_callback_lock_wait_max_us", std::to_string(usb_stats.callback_lock_wait_max_us));
  add("usb_callback_to_submit_max_us", std::to_string(usb_stats.callback_to_submit_max_us));
  add("usb_submit_call_max_us", std::to_string(usb_stats.submit_call_max_us));
  add("usb_consumer_queue_wait_max_us", std::to_string(usb_stats.consumer_queue_wait_max_us));
  add("usb_out_of_order_callbacks", std::to_string(usb_stats.out_of_order_callbacks));
  add("usb_pending_low_water", std::to_string(usb_stats.pending_low_water));
  add("usb_incomplete_frames", std::to_string(usb_incomplete_frames_.load()));
  add("received_complete_frames", std::to_string(received));
  add("published_image_pairs", std::to_string(published));
  add("overwritten_image_pairs", std::to_string(image_overwrites_.load()));
  add("image_decode_failures", std::to_string(image_decode_failures_.load()));
  add("image_pool_exhausted", std::to_string(image_pool_exhausted_.load()));
  add("telemetry_queue_overflow", std::to_string(telemetry_overflows_.load()));
  add("telemetry_queue_batches", std::to_string(telemetry_queue_.Size()));
  add("metadata_queue_capacity", std::to_string(kMetadataQueueCapacity));
  add("metadata_queue_batches", std::to_string(metadata_queue_.Size()));
  add("metadata_dropped_frames", std::to_string(metadata_dropped_.load()));
  add("metadata_publish_errors", std::to_string(metadata_publish_errors_.load()));
  add("metadata_last_error", metadata_error);
  add("published_metadata_frames", std::to_string(metadata_published_.load()));
  add("published_imu_samples", std::to_string(imu_published_samples_.load()));
  add("skipped_unsubscribed_images", std::to_string(skipped_unsubscribed_images_.load()));
  add("intra_process_enabled", intra_process_ ? "true" : "false");
  add("left_color_enabled", publish_left_color_ ? "true" : "false");
  add("left_color_target_fps", std::to_string(left_color_fps_));
  add("published_left_color_frames", std::to_string(left_color_published_.load()));
  add("overwritten_left_color_frames", std::to_string(left_color_overwrites_.load()));
  add("rate_limited_left_color_frames", std::to_string(left_color_rate_limited_.load()));
  add("left_color_faulted", left_color_faulted_.load() ? "true" : "false");
  const auto color_published = left_color_published_.load();
  const double color_fps = (color_published - last_rate_color_) / seconds;
  add("left_color_fps", std::to_string(color_fps));
  last_rate_color_ = color_published;
  const auto timing = [&add](const std::string & name, const StageTiming & stage) {
      const auto value = stage.Read();
      add(name + "_count", std::to_string(value.count));
      add(name + "_mean_us", std::to_string(value.mean_us));
      add(name + "_p99_us", std::to_string(value.p99_us));
      add(name + "_max_us", std::to_string(value.max_us));
    };
  timing("conversion", conversion_timing_);
  timing("image_queue", image_queue_timing_);
  timing("image_publish", publish_timing_);
  timing("complete_to_publish", image_ready_to_publish_timing_);
  timing("telemetry_queue", telemetry_queue_timing_);
  timing("imu_publish", imu_publish_timing_);
  timing("metadata_queue", metadata_queue_timing_);
  timing("metadata_publish", metadata_publish_timing_);
  timing("receive_interval", receive_interval_timing_);
  timing("usb_payload_read", usb_payload_read_timing_);
  timing("usb_consumer_work_gap", usb_consumer_work_gap_timing_);
  timing("usb_assembler_feed", usb_assembler_feed_timing_);
  timing("usb_frame_process", usb_frame_process_timing_);
  timing("left_color_conversion", left_color_conversion_timing_);
  timing("left_color_publish", left_color_publish_timing_);
  if (left_color_faulted_.load()) {
    status.level = std::max<uint8_t>(status.level, 2);
    status.message += "; left color output stopped; inspect log";
  }
  if (fusion_faulted_.load() || pipeline_fault_requested_.load()) {
    status.level = std::max<uint8_t>(status.level, 2);
  }
  if (metadata_dropped_.load() || usb_incomplete_frames_.load()) {
    status.level = std::max<uint8_t>(status.level, 1);
    status.message += "; raw metadata drops or incomplete USB frames recorded; inspect counters";
  }
  auto message_zh = DiagnosticTextZh(status.message);
  if (metadata_dropped_.load()) {message_zh += "；厂家原文发布有丢弃，详见独立计数";}
  if (usb_incomplete_frames_.load()) {message_zh += "；USB 未结束帧已丢弃，详见独立计数";}
  add("message_zh", message_zh);
  add("capture_backend", capture_backend_);
  add("capture_open_attempts", std::to_string(capture_open_attempts_.load()));
  add("capture_connected", capture_connected_.load() ? "true" : "false");
  add("fusion_faulted", fusion_faulted_.load() ? "true" : "false");
  add("rate_limited_image_pairs", std::to_string(image_rate_limited_.load()));
  add("gray_conversions_skipped", std::to_string(gray_conversions_skipped_.load()));
  add("v4l2_rejected_frames", std::to_string(v4l2_rejected_frames_.load()));
  add("v4l2_sequence_drops", std::to_string(v4l2_sequence_drops_.load()));
  const auto imu = imu_published_samples_.load();
  const double imu_hz = (imu - last_rate_imu_) / seconds;
  last_rate_imu_ = imu;
  add("imu_publish_hz", std::to_string(imu_hz));
  if (status_log_interval_sec_ > 0 &&
    std::chrono::duration<double>(now - last_status_log_).count() >= status_log_interval_sec_)
  {
    last_status_log_ = now;
    const auto state = usb_reconnect_suppressed_.load() ? "采集已停止" :
      (fusion_faulted_.load() || pipeline_fault_requested_.load() ? "融合输出已锁止" :
      (capture_connected_.load() ? "采集中" : "等待连接"));
    RCLCPP_INFO(
      get_logger(), "[状态] %s | 接收/灰度/彩色=%.1f/%.1f/%.1f 帧/秒 | IMU=%.1f 样本/秒",
      state, receive_fps, publish_fps, color_fps, imu_hz);
    const std::string transport = capture_backend_ == "u2sc132_usb" ?
      "USB队列峰值=" + std::to_string(usb_queue_high_water_.load()) + "/" +
      std::to_string(usb_queue_capacity_) :
      "内核序号缺帧=" + std::to_string(v4l2_sequence_drops_.load());
    RCLCPP_INFO(
      get_logger(), "[状态] 累计：拒收=%lu，解码失败=%lu，IMU缺口=%lu，IMU去重=%lu，图像覆盖=%lu，限频跳帧=%lu | %s | 转换/发布均耗时=%lu/%lu 微秒",
      static_cast<unsigned long>(usb_rejected_frames_.load() + v4l2_rejected_frames_.load()),
      static_cast<unsigned long>(image_decode_failures_.load()),
      static_cast<unsigned long>(usb_imu_gaps_.load()),
      static_cast<unsigned long>(usb_imu_duplicates_.load()),
      static_cast<unsigned long>(image_overwrites_.load()),
      static_cast<unsigned long>(image_rate_limited_.load()),
      transport.c_str(),
      static_cast<unsigned long>(conversion_timing_.Read().mean_us),
      static_cast<unsigned long>(publish_timing_.Read().mean_us));
  }
  array.status.push_back(std::move(status));
  vendor_diagnostics_pub_->publish(array);
}
}  // namespace stereo_v4l2_camera
