// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
#ifndef STEREO_V4L2_CAMERA__CAMERA_NODE_IMPL_HPP_
#define STEREO_V4L2_CAMERA__CAMERA_NODE_IMPL_HPP_
// Private node state shared by the backend, publication and diagnostic units.
#include <fcntl.h>
#include <linux/videodev2.h>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <poll.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/string.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>
#include "stereo_v4l2_camera/calibration.hpp"
#include "stereo_v4l2_camera/v4l2_support.hpp"
#include "stereo_v4l2_camera/diagnostic_text.hpp"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cctype>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "stereo_v4l2_camera/usb_camera.hpp"
#include "stereo_v4l2_camera/usb_stream_watchdog.hpp"
#include "stereo_v4l2_camera/vendor_metadata.hpp"
#include "stereo_v4l2_camera/capture_pipeline.hpp"
#include "stereo_v4l2_camera/left_color_pipeline.hpp"
#include "stereo_v4l2_camera/camera_node.hpp"

namespace stereo_v4l2_camera
{
class StereoV4l2DirectNode : public rclcpp::Node
{
public:
  explicit StereoV4l2DirectNode(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions(),
    std::unique_ptr<UsbCaptureSource> source = {},
    std::shared_ptr<V4l2Api> v4l2 = {});

  ~StereoV4l2DirectNode() override;

private:
  void StopThreads();

  struct MappedBuffer
  {
    void * start{MAP_FAILED};
    std::size_t length{0};
  };

  using SteadyClock = std::chrono::steady_clock;

  struct StereoFrame
  {
    uint64_t generation{0};
    uint64_t epoch{0};
    SteadyClock::time_point ready{};
    sensor_msgs::msg::Image left_image;
    sensor_msgs::msg::Image right_image;
    sensor_msgs::msg::Image left_color;
    bool has_left_color{false};
  };

  struct PendingImageFrame
  {
    std::vector<uint8_t> image;
    uint32_t stride{0};
    builtin_interfaces::msg::Time stamp;
    uint64_t generation{0};
    uint64_t epoch{0};
    SteadyClock::time_point ready{};
  };

  struct TelemetryBatch
  {
    std::array<sensor_msgs::msg::Imu, stereo_v4l2_camera::kMaxVendorImuSamples> imu;
    std::size_t imu_count{0};
    uint64_t epoch{0};
    uint64_t generation{0};
    SteadyClock::time_point ready{};
  };

  struct MetadataBatch
  {
    std_msgs::msg::String raw;
    SteadyClock::time_point ready{};
  };

  int ExecuteIoctl(int fd, unsigned long request, void * argument);

  void ExecuteValidateParameters();

  sensor_msgs::msg::CameraInfo GetCameraInfoValue(
    const std::string & yaml_path, const std::string & frame_id);

  bool ExecuteOpenDevice();

  bool ExecuteConfigureDevice();

  bool IsCameraControlEnabled(const char * name) const;

  bool ConfigureCameraControlValue(uint32_t control_id, int32_t value, const char * name);

  bool ConfigureOptionalCameraControlValue(
    uint32_t control_id, int32_t value, const char * name);

  bool SetCameraControlValue(
    uint32_t control_id, int32_t requested_value, const char * name,
    bool report_success = true);

  bool ExecuteInitializeSoftwareAutoExposure();

  bool ExecuteConfigureControls();

  bool ExecuteConfigureExposureControls();

  bool ExecuteInitializeBuffers();

  bool ExecuteStartStreaming();

  void ExecuteCloseDevice();

  builtin_interfaces::msg::Time GetFrameTimestampValue(const v4l2_buffer & buffer);

  bool IsFrameValid(const v4l2_buffer & buffer) const;

  cv::Mat DecodeStereoMjpeg(const uint8_t * source, std::size_t source_size);

  std::shared_ptr<StereoFrame> GetStereoFrameValue(
    const uint8_t * source, std::size_t source_size,
    const builtin_interfaces::msg::Time & stamp, uint64_t generation, uint32_t stride,
    const cv::Mat & decoded_mjpeg = {}, uint64_t mjpeg_decode_us = 0);

  double GetImageBrightnessValue(const sensor_msgs::msg::Image & image) const;

  double GetFrameBrightnessValue(const StereoFrame & frame) const;

  void ExecuteUpdateSoftwareAutoExposure(const StereoFrame & frame);

  bool ExecutePublishFrame(std::shared_ptr<StereoFrame> frame);

  void ConvertLeftColor(
    const uint8_t * source, std::size_t size, uint32_t stride,
    const builtin_interfaces::msg::Time & stamp, sensor_msgs::msg::Image & image);
  void PublishLeftColor(sensor_msgs::msg::Image & image);

  void QueueLeftColor(const std::shared_ptr<PendingImageFrame> & raw);

  void ExecuteLeftColorLoop();

  void ExecuteLeftColorLoopBody();

  static uint64_t ElapsedUs(SteadyClock::time_point since);

  void ExecuteQueueLatestFrame(std::shared_ptr<StereoFrame> frame);

  bool ImageTelemetryReady(uint64_t generation) const;

  std::shared_ptr<StereoFrame> ExecuteConvertRawFrame(
    const std::shared_ptr<PendingImageFrame> & raw);

  void ExecutePublisherLoop();

  bool GrayDemand() const;

  bool ImageDemand() const;

  void QueueRawFrame(std::shared_ptr<PendingImageFrame> raw);

  void ExecutePublisherLoopBody();

  void ExecuteCaptureLoop();

  void ExecuteCaptureLoopBody();

  void PublishUsbDiagnostics(uint8_t level, const std::string & message);

  void ExecutePublishUsbDiagnostics();

  void InvalidateFusionOutput(const std::string & reason);

  void MarkTelemetryReady(uint64_t generation);

  bool QueueTelemetry(const std::shared_ptr<TelemetryBatch> & batch);

  void ExecuteTelemetryLoop();

  void QueueMetadata(const UsbStereoFrame & input);

  void ExecuteMetadataLoop();

  void UpdateUsbReceiveStats(const UsbReceiveStats & stats);

  static int64_t MapRosTimestamp(
    const DeviceClockMapper & clock, int64_t device_us, int64_t offset_ns = 0);

  void ExecuteProcessUsbFrame(
    UsbStereoFrame & input, const cv::Mat & decoded_mjpeg, uint64_t mjpeg_decode_us);

  void ExecuteUsbCaptureLoop();

  std::shared_ptr<V4l2Api> v4l2_;
  ExposureRange exposure_range_;
  bool stop_on_imu_gap_{true}, require_calibration_{false};
  double status_log_interval_sec_{5};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_;
  std::atomic<bool> capture_connected_{false}, fusion_faulted_{false};
  std::atomic<uint64_t> v4l2_received_frames_{0}, v4l2_rejected_frames_{0}, v4l2_sequence_drops_{0};
  std::atomic<uint64_t> capture_open_attempts_{0}, image_decode_failures_{0};
  std::atomic<uint64_t> image_rate_limited_{0}, gray_conversions_skipped_{0};
  uint64_t last_rate_imu_{0};
  SteadyClock::time_point last_status_log_{SteadyClock::now()};
  FaultLogGate fault_log_gate_;
  std::string device_;
  int width_{1280};
  int height_{480};
  std::string pixel_format_name_{"YUYV"};
  uint32_t pixel_format_fourcc_{V4L2_PIX_FMT_YUYV};
  int fps_{15};
  int publish_fps_{0};
  bool publish_left_color_{false};
  int left_color_fps_{15};
  int qos_depth_{4};
  bool reliable_qos_{false};
  int image_qos_depth_{0};
  int imu_qos_depth_{0};
  bool imu_reliable_qos_{false};
  bool publish_vendor_metadata_{true};
  bool skip_unsubscribed_images_{false};
  bool intra_process_{false};
  int buffer_count_{4};
  int poll_timeout_ms_{1000};
  int reconnect_delay_ms_{1000};
  bool swap_left_right_{true};
  bool rotate_180_{false};
  bool apply_camera_controls_{true};
  int brightness_{50};
  int contrast_{0};
  int saturation_{56};
  int hue_{0};
  bool white_balance_automatic_{false};
  int white_balance_temperature_{4600};
  int gamma_{100};
  int gain_{10};
  int power_line_frequency_{0};
  int sharpness_{0};
  int backlight_compensation_{0};
  int auto_exposure_{V4L2_EXPOSURE_MANUAL};
  int exposure_time_absolute_{10000};
  bool software_auto_exposure_{false};
  int software_auto_exposure_target_{105};
  int software_auto_exposure_min_{10};
  int software_auto_exposure_max_{0};
  int software_auto_exposure_deadband_{5};
  int software_auto_exposure_update_interval_{10};
  double software_auto_exposure_response_{0.25};
  int software_auto_exposure_effective_min_{1};
  int software_auto_exposure_effective_max_{1};
  int software_auto_exposure_current_{100};
  uint64_t software_auto_exposure_frame_counter_{0};
  int exposure_dynamic_framerate_{-1};
  int focus_automatic_continuous_{-1};
  int focus_absolute_{-1};
  std::vector<std::string> disabled_camera_controls_;
  std::string left_frame_id_;
  std::string right_frame_id_;
  double camera_time_offset_ms_{0.0};

  int fd_{-1};
  bool streaming_{false};
  uint32_t bytes_per_line_{0};
  std::vector<MappedBuffer> buffers_;
  uint32_t last_sequence_{0};
  bool last_sequence_valid_{false};
  std::atomic<bool> running_{false};
  std::thread capture_thread_;
  std::thread publisher_thread_;
  std::thread telemetry_thread_;
  std::thread metadata_thread_;
  std::thread left_color_thread_;
  std::mutex left_color_mutex_;
  std::condition_variable left_color_condition_;
  std::shared_ptr<PendingImageFrame> latest_left_color_;
  std::atomic<bool> left_color_faulted_{false};
  std::atomic<uint64_t> left_color_published_{0};
  std::atomic<uint64_t> left_color_overwrites_{0};
  std::atomic<uint64_t> left_color_rate_limited_{0};
  StageTiming left_color_conversion_timing_;
  StageTiming left_color_publish_timing_;

  std::mutex frame_mutex_;
  std::condition_variable frame_condition_;
  std::shared_ptr<StereoFrame> latest_frame_;
  std::shared_ptr<PendingImageFrame> latest_raw_frame_;
  std::unique_ptr<BufferPool<StereoFrame>> image_pool_;
  std::unique_ptr<BufferPool<PendingImageFrame>> raw_pool_;
  std::unique_ptr<BufferPool<TelemetryBatch>> telemetry_pool_;
  BoundedQueue<std::shared_ptr<TelemetryBatch>> telemetry_queue_{8};
  static constexpr std::size_t kMetadataQueueCapacity = 64;
  std::unique_ptr<BufferPool<MetadataBatch>> metadata_pool_;
  BoundedQueue<std::shared_ptr<MetadataBatch>> metadata_queue_{kMetadataQueueCapacity};
  std::atomic<uint64_t> metadata_dropped_{0}, metadata_publish_errors_{0};
  std::atomic<uint64_t> metadata_published_{0};
  StageTiming metadata_queue_timing_, metadata_publish_timing_, imu_publish_timing_;
  std::atomic<uint64_t> telemetry_done_generation_{0};
  std::atomic<uint64_t> output_epoch_{0};
  std::atomic<bool> pipeline_fault_requested_{false};
  bool pipeline_fault_latched_{false};
  std::atomic<uint64_t> image_overwrites_{0};
  std::atomic<uint64_t> image_pool_exhausted_{0};
  std::atomic<uint64_t> telemetry_overflows_{0};
  std::atomic<uint64_t> imu_published_samples_{0};
  std::atomic<uint64_t> skipped_unsubscribed_images_{0};
  StageTiming conversion_timing_;
  StageTiming image_queue_timing_;
  StageTiming publish_timing_;
  StageTiming image_ready_to_publish_timing_;
  StageTiming telemetry_queue_timing_;
  StageTiming receive_interval_timing_;
  StageTiming usb_payload_read_timing_;
  StageTiming usb_consumer_work_gap_timing_;
  StageTiming usb_assembler_feed_timing_;
  StageTiming usb_frame_process_timing_;
  uint64_t frame_generation_{0};
  std::atomic<uint64_t> published_frame_count_{0};

  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr left_image_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr right_image_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr left_color_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr left_info_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr right_info_pub_;
  sensor_msgs::msg::CameraInfo left_info_;
  sensor_msgs::msg::CameraInfo right_info_;
  std::string capture_backend_;
  std::unique_ptr<UsbCaptureSource> usb_source_;
  bool enable_imu_{false};
  bool independent_images_{false};
  void ProcessIndependentYuyv(UsbStereoFrame & input);
  std::string usb_serial_;
  int usb_transfer_count_{16};
  int usb_queue_capacity_{256};
  bool usb_stop_on_error_{false};
  bool usb_clock_sync_{false};
  bool usb_require_usb3_{false}, usb_trace_lifecycle_{false};
  int usb_startup_timeout_ms_{3000}, usb_idle_timeout_ms_{3000};
  int usb_shutdown_timeout_ms_{3000};
  int64_t last_usb_image_ns_{0}, last_usb_imu_ns_{0};
  std::atomic<double> clock_rate_ppm_{0}, clock_residual_ms_{0};
  std::atomic<uint64_t> clock_fit_updates_{0}, clock_fit_points_{0};
  std::atomic<bool> usb_reconnect_suppressed_{false};
  std::atomic<uint64_t> usb_queue_high_water_{0}, usb_queue_overflows_{0};
  std::atomic<uint64_t> usb_stats_snapshot_skipped_{0};
  std::mutex usb_stats_mutex_;
  UsbReceiveStats usb_receive_stats_;
  std::atomic<uint64_t> usb_incomplete_frames_{0};
  std::atomic<uint16_t> usb_actual_product_{0};
  std::string imu_frame_id_;
  double gyro_lsb_per_deg_s_{0.0};
  double accel_lsb_per_g_{0.0};
  stereo_v4l2_camera::VendorTimeline vendor_timeline_;
  stereo_v4l2_camera::DeviceClockMapper vendor_clock_;
  std::atomic<bool> usb_image_host_clock_{false};
  std::atomic<uint64_t> usb_metadata_free_frames_{0};
  std::atomic<uint64_t> usb_received_frames_{0};
  std::atomic<uint64_t> usb_accepted_frames_{0};
  std::atomic<uint64_t> usb_rejected_frames_{0};
  std::atomic<uint64_t> usb_missing_frames_{0};
  std::atomic<uint64_t> usb_imu_gaps_{0};
  std::atomic<uint64_t> usb_imu_duplicates_{0};
  SteadyClock::time_point last_complete_frame_{};
  SteadyClock::time_point last_rate_report_{SteadyClock::now()};
  uint64_t last_rate_received_{0};
  uint64_t last_rate_published_{0};
  uint64_t last_rate_color_{0};
  std::mutex diagnostic_mutex_;
  uint8_t diagnostic_level_{1};
  std::string diagnostic_message_{"waiting for camera"};
  std::string pending_fault_message_;
  std::string metadata_last_error_;
  rclcpp::TimerBase::SharedPtr diagnostic_timer_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr vendor_metadata_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr vendor_diagnostics_pub_;
};
}  // namespace stereo_v4l2_camera
#endif  // STEREO_V4L2_CAMERA__CAMERA_NODE_IMPL_HPP_
