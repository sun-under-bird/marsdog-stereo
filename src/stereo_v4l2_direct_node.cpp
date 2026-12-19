// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
#include "camera_node_impl.hpp"
#include <rclcpp_components/register_node_macro.hpp>

namespace stereo_v4l2_camera
{
StereoV4l2DirectNode::StereoV4l2DirectNode(
  const rclcpp::NodeOptions & options,
  std::unique_ptr<UsbCaptureSource> source,
  std::shared_ptr<V4l2Api> v4l2)
: Node("stereo_v4l2_direct_node", options), intra_process_(options.use_intra_process_comms())
{
  v4l2_ = v4l2 ? std::move(v4l2) : std::make_shared<V4l2Api>();
  usb_source_ = source ? std::move(source) : std::make_unique<UsbCamera>();
  device_ = declare_parameter<std::string>(
    "video_device",
    "/dev/v4l/by-id/usb-USB_Camera_USB_Camera_01.00.00-video-index0");
  width_ = declare_parameter<int>("image_width", 1280);
  height_ = declare_parameter<int>("image_height", 480);
  pixel_format_name_ = declare_parameter<std::string>("pixel_format", "YUYV");
  fps_ = declare_parameter<int>("framerate", 15);
  publish_fps_ = declare_parameter<int>("publish_framerate", 0);
  publish_left_color_ = declare_parameter<bool>("publish_left_color", false);
  left_color_fps_ = declare_parameter<int>("left_color_framerate", 15);
  qos_depth_ = declare_parameter<int>("qos_depth", 4);
  reliable_qos_ = declare_parameter<bool>("reliable_qos", false);
  image_qos_depth_ = declare_parameter<int>("image_qos_depth", 0);
  imu_qos_depth_ = declare_parameter<int>("imu_qos_depth", 0);
  imu_reliable_qos_ = declare_parameter<bool>("imu_reliable_qos", reliable_qos_);
  publish_vendor_metadata_ = declare_parameter<bool>("publish_vendor_metadata", true);
  skip_unsubscribed_images_ = declare_parameter<bool>("skip_unsubscribed_images", false);
  buffer_count_ = declare_parameter<int>("buffer_count", 4);
  poll_timeout_ms_ = declare_parameter<int>("poll_timeout_ms", 1000);
  reconnect_delay_ms_ = declare_parameter<int>("reconnect_delay_ms", 1000);
  swap_left_right_ = declare_parameter<bool>("swap_left_right", true);
  rotate_180_ = declare_parameter<bool>("rotate_180", false);
  apply_camera_controls_ = declare_parameter<bool>("apply_camera_controls", true);
  brightness_ = declare_parameter<int>("brightness", 50);
  contrast_ = declare_parameter<int>("contrast", 0);
  saturation_ = declare_parameter<int>("saturation", 56);
  hue_ = declare_parameter<int>("hue", 0);
  white_balance_automatic_ = declare_parameter<bool>("white_balance_automatic", false);
  white_balance_temperature_ = declare_parameter<int>("white_balance_temperature", 4600);
  gamma_ = declare_parameter<int>("gamma", 100);
  gain_ = declare_parameter<int>("gain", 10);
  power_line_frequency_ = declare_parameter<int>("power_line_frequency", 0);
  sharpness_ = declare_parameter<int>("sharpness", 0);
  backlight_compensation_ = declare_parameter<int>("backlight_compensation", 0);
  auto_exposure_ = declare_parameter<int>("auto_exposure", V4L2_EXPOSURE_MANUAL);
  exposure_time_absolute_ = declare_parameter<int>("exposure_time_absolute", 10000);
  software_auto_exposure_ = declare_parameter<bool>("software_auto_exposure", false);
  software_auto_exposure_target_ = declare_parameter<int>(
    "software_auto_exposure_target", 105);
  software_auto_exposure_min_ = declare_parameter<int>(
    "software_auto_exposure_min", 10);
  software_auto_exposure_max_ = declare_parameter<int>(
    "software_auto_exposure_max", 0);
  software_auto_exposure_deadband_ = declare_parameter<int>(
    "software_auto_exposure_deadband", 5);
  software_auto_exposure_update_interval_ = declare_parameter<int>(
    "software_auto_exposure_update_interval", 10);
  software_auto_exposure_response_ = declare_parameter<double>(
    "software_auto_exposure_response", 0.25);
  // A negative value leaves an optional control unchanged. Some cameras do not expose these.
  exposure_dynamic_framerate_ = declare_parameter<int>(
    "exposure_dynamic_framerate", -1);
  focus_automatic_continuous_ = declare_parameter<int>(
    "focus_automatic_continuous", -1);
  focus_absolute_ = declare_parameter<int>("focus_absolute", -1);
  disabled_camera_controls_ = declare_parameter<std::vector<std::string>>(
    "disabled_camera_controls", std::vector<std::string>{});
  left_frame_id_ = declare_parameter<std::string>(
    "left_frame_id", "camera_left_frame");
  right_frame_id_ = declare_parameter<std::string>(
    "right_frame_id", "camera_right_frame");
  camera_time_offset_ms_ = declare_parameter<double>("camera_time_offset_ms", 0.0);
  const std::string left_info_path = declare_parameter<std::string>(
    "left_camera_info_file", "");
  const std::string right_info_path = declare_parameter<std::string>(
    "right_camera_info_file", "");
  capture_backend_ = declare_parameter<std::string>("capture_backend", "v4l2");
  enable_imu_ = declare_parameter<bool>("enable_imu", false);
  usb_serial_ = declare_parameter<std::string>("usb_serial", "");
  usb_transfer_count_ = declare_parameter<int>("usb_transfer_count", 16);
  usb_queue_capacity_ = declare_parameter<int>("usb_queue_capacity", 256);
  usb_stop_on_error_ = declare_parameter<bool>("usb_stop_on_error", false);
  usb_clock_sync_ = declare_parameter<bool>("usb_clock_sync", false);
  usb_require_usb3_ = declare_parameter<bool>("usb_require_usb3", false);
  usb_trace_lifecycle_ = declare_parameter<bool>("usb_trace_lifecycle", false);
  usb_startup_timeout_ms_ = declare_parameter<int>("usb_startup_timeout_ms", 3000);
  usb_idle_timeout_ms_ = declare_parameter<int>("usb_idle_timeout_ms", 3000);
  usb_shutdown_timeout_ms_ = declare_parameter<int>("usb_shutdown_timeout_ms", 3000);
  if (usb_startup_timeout_ms_ < 100 || usb_startup_timeout_ms_ > 120000 ||
    usb_idle_timeout_ms_ < 100 || usb_idle_timeout_ms_ > 120000 ||
    usb_shutdown_timeout_ms_ < 100 || usb_shutdown_timeout_ms_ > 30000)
  {
    throw std::invalid_argument("USB 启动/空闲/关闭超时参数超出范围");
  }
  vendor_clock_ = stereo_v4l2_camera::DeviceClockMapper(usb_clock_sync_);
  if ((usb_transfer_count_ != 0 && (usb_transfer_count_ < 2 || usb_transfer_count_ > 64)) ||
    usb_queue_capacity_ < std::max(2, usb_transfer_count_) || usb_queue_capacity_ > 4096)
  {
    throw std::invalid_argument("USB 并发请求数或完成队列容量不合法");
  }
  imu_frame_id_ = declare_parameter<std::string>("imu_frame_id", "camera_imu_frame");
  gyro_lsb_per_deg_s_ = declare_parameter<double>("gyro_lsb_per_deg_s", 0.0);
  accel_lsb_per_g_ = declare_parameter<double>("accel_lsb_per_g", 0.0);
  independent_images_ = declare_parameter<bool>("independent_images", false);
  vendor_timeline_.check_imu = enable_imu_;
  stop_on_imu_gap_ = declare_parameter<bool>("stop_on_imu_gap", true);
  vendor_timeline_.stop_on_imu_gap = stop_on_imu_gap_;
  vendor_timeline_.require_exposure = declare_parameter<bool>("require_valid_exposure", true);
  const double max_imu_gap_ms = declare_parameter<double>("max_imu_gap_ms", 20.0);
  const double max_imu_frame_offset_ms = declare_parameter<double>(
    "max_imu_frame_offset_ms",
    100.0);
  if (capture_backend_ != "v4l2" && capture_backend_ != "u2sc132_usb") {
    throw std::invalid_argument("capture_backend 仅支持 v4l2 或 u2sc132_usb");
  }
  if (enable_imu_ && capture_backend_ != "u2sc132_usb") {
    throw std::invalid_argument("IMU 需要 u2sc132_usb 后端；普通 UVCH 会截断厂家数据");
  }
  if (!std::isfinite(max_imu_gap_ms) || max_imu_gap_ms < 0.001 || max_imu_gap_ms > 60000 ||
    !std::isfinite(max_imu_frame_offset_ms) || max_imu_frame_offset_ms < 0.001 ||
    max_imu_frame_offset_ms > 60000)
  {
    throw std::invalid_argument("IMU 时间阈值必须是 0.001～60000 毫秒范围内的有限数");
  }
  vendor_timeline_.max_imu_gap_us = static_cast<int64_t>(max_imu_gap_ms * 1000);
  vendor_timeline_.max_imu_frame_offset_us = static_cast<int64_t>(max_imu_frame_offset_ms * 1000);
  if (enable_imu_ && (!std::isfinite(gyro_lsb_per_deg_s_) || gyro_lsb_per_deg_s_ <= 0 ||
    !std::isfinite(accel_lsb_per_g_) || accel_lsb_per_g_ <= 0 || imu_frame_id_.empty()))
  {
    throw std::invalid_argument(
            "启用 IMU 需要明确的正数换算系数 gyro_lsb_per_deg_s、accel_lsb_per_g 和非空 imu_frame_id");
  }
  if (enable_imu_) {
    stereo_v4l2_camera::ConvertImuToSi({}, gyro_lsb_per_deg_s_, accel_lsb_per_g_);
  }
  if (capture_backend_ == "u2sc132_usb" &&
    (!std::isfinite(camera_time_offset_ms_) || std::abs(camera_time_offset_ms_) > 60000))
  {
    throw std::invalid_argument("USB camera_time_offset_ms 必须是 ±60000 毫秒内的有限数");
  }
  if (capture_backend_ == "u2sc132_usb" &&
    (apply_camera_controls_ || software_auto_exposure_ ||
    get_parameter("use_sim_time").as_bool()))
  {
    throw std::invalid_argument(
            "u2sc132_usb 要求 apply_camera_controls=false、software_auto_exposure=false、"
            "use_sim_time=false；相机控件仅在 V4L2 后端实现");
  }

  require_calibration_ = declare_parameter<bool>("require_camera_calibration", false);
  status_log_interval_sec_ = declare_parameter<double>("status_log_interval_sec", 5.0);
  if (!std::isfinite(status_log_interval_sec_) || status_log_interval_sec_ < 0 ||
    status_log_interval_sec_ > 3600)
  {
    throw std::invalid_argument("status_log_interval_sec 必须在 0～3600 秒内，0 关闭状态摘要");
  }
  ExecuteValidateParameters();
  // These settings configure buffers, controls and publishers at startup only.
  parameter_callback_ = add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & parameters) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = true;
      for (const auto & parameter : parameters) {
        if (parameter.get_name() == "use_sim_time" && capture_backend_ == "v4l2") {continue;}
        if (has_parameter(parameter.get_name()) &&
        get_parameter(parameter.get_name()).get_parameter_value() ==
        parameter.get_parameter_value()) {continue;}
        result.successful = false;
        result.reason = "相机参数仅在启动时生效，请修改启动配置后重启：" + parameter.get_name();
        break;
      }
      return result;
    });

  auto qos = rclcpp::SensorDataQoS().keep_last(image_qos_depth_ ? image_qos_depth_ : qos_depth_);
  if (reliable_qos_) {
    qos.reliable();
  }
  left_image_pub_ = create_publisher<sensor_msgs::msg::Image>(
    "/cam0/image_raw", qos);
  right_image_pub_ = create_publisher<sensor_msgs::msg::Image>(
    "/cam1/image_raw", qos);
  left_info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>(
    "/cam0/camera_info", qos);
  right_info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>(
    "/cam1/camera_info", qos);
  if (publish_left_color_) {
    // V4L2 publishes the triplet together. Native USB retains its independent preview.
    auto color_qos = rclcpp::SensorDataQoS();
    color_qos.keep_last(1);
    left_color_pub_ = create_publisher<sensor_msgs::msg::Image>(
      "/cam0/image_color", capture_backend_ == "v4l2" ? qos : color_qos);
  }

  left_info_ = GetCameraInfoValue(left_info_path, left_frame_id_);
  right_info_ = GetCameraInfoValue(right_info_path, right_frame_id_);
  image_pool_ = std::make_unique<BufferPool<StereoFrame>>(
    3, [this](StereoFrame & frame) {
      const auto size = static_cast<std::size_t>(width_ / 2) * height_;
      frame.left_image.data.resize(size);
      frame.right_image.data.resize(size);
      if (capture_backend_ == "v4l2" && publish_left_color_) {
        frame.left_color.data.resize(size * 3);
      }
    });
  if (capture_backend_ == "u2sc132_usb") {
    if (left_info_.width != static_cast<unsigned>(width_ / 2) ||
      right_info_.width != static_cast<unsigned>(width_ / 2) ||
      left_info_.height != static_cast<unsigned>(height_) ||
      right_info_.height != static_cast<unsigned>(height_))
    {
      throw std::invalid_argument("CameraInfo 标定尺寸必须与每眼图像一致");
    }
    vendor_metadata_pub_ = create_publisher<std_msgs::msg::String>("~/vendor_metadata", qos);
    if (enable_imu_) {
      auto imu_qos = rclcpp::SensorDataQoS().keep_last(
        imu_qos_depth_ ? imu_qos_depth_ : qos_depth_);
      if (imu_reliable_qos_) {imu_qos.reliable();}
      imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("~/imu", imu_qos);
    } else {
      RCLCPP_WARN(
        get_logger(), "[启动] 标准 SI IMU 已关闭；原始数据按 publish_vendor_metadata 配置发布");
    }
    telemetry_pool_ = std::make_unique<BufferPool<TelemetryBatch>>(
      10, [this](auto & batch) {
        for (auto & imu : batch.imu) {
          imu.header.frame_id = imu_frame_id_;
          imu.orientation_covariance[0] = -1.0;
        }
      });
    if (publish_vendor_metadata_) {
      metadata_pool_ = std::make_unique<BufferPool<MetadataBatch>>(
        kMetadataQueueCapacity + 2, [](auto & batch) {
          batch.raw.data.reserve(stereo_v4l2_camera::kExtendedVendorMetadataSize * 2 + 32);
        });
    }
  }
  if (capture_backend_ != "v4l2" || !publish_left_color_) {
    raw_pool_ = std::make_unique<BufferPool<PendingImageFrame>>(
      publish_left_color_ ? 5 : 3, [this](auto & frame) {
        frame.image.reserve(static_cast<std::size_t>(width_) * height_ * 2);
      });
  }
  rclcpp::PublisherOptions diagnostic_options;
  // Humble intra-process transport requires volatile durability. Retain the
  // existing latched diagnostic endpoint on DDS even in a component container.
  diagnostic_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
  vendor_diagnostics_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
    "~/diagnostics", rclcpp::QoS(1).reliable().transient_local(), diagnostic_options);
  diagnostic_timer_ = create_wall_timer(
    std::chrono::seconds(1), [this]() {ExecutePublishUsbDiagnostics();});
  RCLCPP_INFO(
    get_logger(), "[启动] 后端=%s | 拼接=%dx%d（每眼 %dx%d）| %s %d 帧/秒",
    capture_backend_ == "u2sc132_usb" ? "原生 USB/libusb" : "V4L2",
    width_, height_, width_ / 2, height_, pixel_format_name_.c_str(), fps_);
  RCLCPP_INFO(
    get_logger(), "[启动] 灰度限频=%d（0=不限）| 彩色=%s | 图像/IMU 队列=%d/%d | 进程内传输=%s",
    publish_fps_, publish_left_color_ ? "开启" : "关闭",
    image_qos_depth_ ? image_qos_depth_ : qos_depth_,
    imu_qos_depth_ ? imu_qos_depth_ : qos_depth_, intra_process_ ? "开启" : "关闭");
  if (capture_backend_ == "u2sc132_usb") {
    RCLCPP_INFO(
      get_logger(), "[启动] USB 序列号=%s | 并发请求=%d | 接收队列=%d | 故障后=%s",
      usb_serial_.empty() ? "自动选择唯一设备" : usb_serial_.c_str(),
      usb_transfer_count_, usb_queue_capacity_, usb_stop_on_error_ ? "停止采集" : "允许重连");
    if (enable_imu_) {
      RCLCPP_INFO(
        get_logger(), "[启动] IMU 换算系数：陀螺=%.6g LSB/(°/s)，加速度=%.6g LSB/g | 缺口策略=%s",
        gyro_lsb_per_deg_s_, accel_lsb_per_g_, stop_on_imu_gap_ ? "锁止融合输出" : "继续诊断采集");
      if (!stop_on_imu_gap_) {
        RCLCPP_WARN(get_logger(), "[时序] 已允许 IMU 缺口后继续输出；该模式用于诊断，不代表可用于惯性融合");
      }
    }
  }

  if (publish_fps_ > 0) {
    RCLCPP_INFO(
      get_logger(), "[启动] 按源图像时间选择帧，发布上限=%d 帧/秒",
      publish_fps_);
  }

  running_.store(true);
  try {
    publisher_thread_ = std::thread(&StereoV4l2DirectNode::ExecutePublisherLoop, this);
    if (publish_left_color_ && capture_backend_ == "u2sc132_usb") {
      left_color_thread_ = std::thread(&StereoV4l2DirectNode::ExecuteLeftColorLoop, this);
    }
    if (capture_backend_ == "u2sc132_usb") {
      telemetry_thread_ = std::thread(&StereoV4l2DirectNode::ExecuteTelemetryLoop, this);
      if (publish_vendor_metadata_) {
        metadata_thread_ = std::thread(&StereoV4l2DirectNode::ExecuteMetadataLoop, this);
      }
      capture_thread_ = std::thread(&StereoV4l2DirectNode::ExecuteUsbCaptureLoop, this);
    } else {
      capture_thread_ = std::thread(&StereoV4l2DirectNode::ExecuteCaptureLoop, this);
    }
  } catch (...) {
    StopThreads();
    throw;
  }
}

StereoV4l2DirectNode::~StereoV4l2DirectNode()
{
  StopThreads();
  ExecuteCloseDevice();
}

void StereoV4l2DirectNode::StopThreads()
{
  {
    // Both condition-variable predicates read running_. Synchronize the state
    // change with their locks so shutdown cannot notify between check and wait.
    std::scoped_lock lock(frame_mutex_, left_color_mutex_);
    running_.store(false);
  }
  if (diagnostic_timer_) {diagnostic_timer_->cancel();}
  frame_condition_.notify_all();
  left_color_condition_.notify_all();
  telemetry_queue_.Close();
  metadata_queue_.Close();
  if (capture_thread_.joinable()) {
    capture_thread_.join();
  }
  if (publisher_thread_.joinable()) {
    publisher_thread_.join();
  }
  if (telemetry_thread_.joinable()) {telemetry_thread_.join();}
  if (metadata_thread_.joinable()) {metadata_thread_.join();}
  if (left_color_thread_.joinable()) {left_color_thread_.join();}
  // Release leases before their owning pool and its mutex members are destroyed.
  latest_left_color_.reset();
  RCLCPP_INFO(get_logger(), "[退出] 采集与发布线程已结束");
}

void StereoV4l2DirectNode::ExecuteValidateParameters()
{
  // 直采节点支持等宽拼接的YUYV或MJPEG双目图。
  if (width_ < 2 || width_ % 2 != 0 || height_ <= 0 || fps_ <= 0 || publish_fps_ < 0 ||
    publish_fps_ > 1000000)
  {
    throw std::invalid_argument(
            "图像宽度必须为偶数，尺寸/采集帧率必须为正数；发布帧率必须在 0～1000000 内");
  }
  if (qos_depth_ <= 0 || image_qos_depth_ < 0 || imu_qos_depth_ < 0 ||
    buffer_count_ < 2 || poll_timeout_ms_ <= 0 ||
    reconnect_delay_ms_ <= 0)
  {
    throw std::invalid_argument(
            "qos_depth 必须为正数，buffer_count 至少为 2，超时必须为正数");
  }
  if (static_cast<uint64_t>(width_) * height_ * 2 > 32U * 1024U * 1024U) {
    throw std::invalid_argument("单帧图像超过 32 MiB 内存上限");
  }
  if (!std::isfinite(camera_time_offset_ms_)) {
    throw std::invalid_argument("camera_time_offset_ms 必须是有限数");
  }
  if (software_auto_exposure_) {
    // 软件闭环需要相机保持手动模式，节点才能逐帧更新绝对曝光时间。
    if (!apply_camera_controls_ || auto_exposure_ != V4L2_EXPOSURE_MANUAL ||
      !IsCameraControlEnabled("exposure_time_absolute"))
    {
      throw std::invalid_argument(
              "软件自动曝光需要启用相机控件、手动曝光模式和 exposure_time_absolute 控件");
    }
    if (software_auto_exposure_target_ <= 0 || software_auto_exposure_target_ >= 255 ||
      software_auto_exposure_min_ <= 0 ||
      (software_auto_exposure_max_ > 0 &&
      software_auto_exposure_max_ < software_auto_exposure_min_) ||
      exposure_time_absolute_ < software_auto_exposure_min_ ||
      (software_auto_exposure_max_ > 0 &&
      exposure_time_absolute_ > software_auto_exposure_max_) ||
      software_auto_exposure_deadband_ < 0 ||
      software_auto_exposure_update_interval_ <= 0 ||
      !std::isfinite(software_auto_exposure_response_) ||
      software_auto_exposure_response_ <= 0.0 || software_auto_exposure_response_ > 1.0)
    {
      throw std::invalid_argument(
              "软件曝光的目标、范围、死区、间隔或响应系数无效");
    }
  }

  std::transform(
    pixel_format_name_.begin(), pixel_format_name_.end(), pixel_format_name_.begin(),
    [](unsigned char character) {return static_cast<char>(std::toupper(character));});
  if (pixel_format_name_ == "YUYV" || pixel_format_name_ == "YUY2") {
    pixel_format_name_ = "YUYV";
    pixel_format_fourcc_ = V4L2_PIX_FMT_YUYV;
  } else if (pixel_format_name_ == "MJPEG" || pixel_format_name_ == "MJPG") {
    pixel_format_name_ = "MJPEG";
    pixel_format_fourcc_ = V4L2_PIX_FMT_MJPEG;
  } else {
    throw std::invalid_argument("pixel_format 仅支持 YUYV 或 MJPEG");
  }
  if (left_color_fps_ <= 0 || left_color_fps_ > 240) {
    throw std::invalid_argument("left_color_framerate 必须在 1～240 帧/秒范围内");
  }
  if (independent_images_ &&
    (capture_backend_ != "u2sc132_usb" || pixel_format_fourcc_ != V4L2_PIX_FMT_YUYV ||
    stop_on_imu_gap_))
  {
    throw std::invalid_argument("independent_images needs USB YUYV and stop_on_imu_gap=false");
  }
  if (rotate_180_ && pixel_format_fourcc_ != V4L2_PIX_FMT_YUYV) {
    throw std::invalid_argument("每眼旋转 180° 需要 YUYV 格式");
  }
  if (publish_left_color_ && (pixel_format_fourcc_ != V4L2_PIX_FMT_YUYV || width_ % 4 != 0)) {
    throw std::invalid_argument("左目彩色要求 YUYV 格式且拼接宽度可被 4 整除");
  }
  if (publish_left_color_ && capture_backend_ == "v4l2") {
    left_color_fps_ = publish_fps_ ? publish_fps_ : fps_;
  }
}

sensor_msgs::msg::CameraInfo StereoV4l2DirectNode::GetCameraInfoValue(
  const std::string & yaml_path, const std::string & frame_id)
{
  auto calibration = LoadCameraCalibration(yaml_path, width_ / 2, height_, frame_id);
  if (calibration.calibrated) {
    RCLCPP_INFO(get_logger(), "[标定] %s：已加载 %s", frame_id.c_str(), yaml_path.c_str());
  } else {
    const auto reason = calibration.error.empty() ? "未提供标定文件" : calibration.error;
    if (require_calibration_) {
      throw std::invalid_argument("[标定] " + frame_id + "：" + reason);
    }
    RCLCPP_WARN(
      get_logger(), "[标定] %s：%s；发布完整的未标定 CameraInfo（K=0）",
      frame_id.c_str(), reason.c_str());
  }
  return calibration.info;
}


std::shared_ptr<rclcpp::Node> MakeCameraNode(
  const rclcpp::NodeOptions & options, std::unique_ptr<UsbCaptureSource> source)
{
  return std::make_shared<StereoV4l2DirectNode>(options, std::move(source));
}
std::shared_ptr<rclcpp::Node> MakeV4l2CameraNode(
  const rclcpp::NodeOptions & options, std::shared_ptr<V4l2Api> api)
{
  return std::make_shared<StereoV4l2DirectNode>(options, nullptr, std::move(api));
}
}  // namespace stereo_v4l2_camera

RCLCPP_COMPONENTS_REGISTER_NODE(stereo_v4l2_camera::StereoV4l2DirectNode)
