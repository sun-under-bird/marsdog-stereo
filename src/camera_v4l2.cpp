// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
#include "camera_node_impl.hpp"

#include <cstdio>

namespace stereo_v4l2_camera
{
int StereoV4l2DirectNode::ExecuteIoctl(int fd, unsigned long request, void * argument)
{
  // ioctl 被信号中断时自动重试。
  int result;
  do {
    result = v4l2_->Ioctl(fd, request, argument);
  } while (result == -1 && errno == EINTR);
  return result;
}

bool StereoV4l2DirectNode::ExecuteOpenDevice()
{
  ExecuteCloseDevice();
  ++capture_open_attempts_;
  RCLCPP_DEBUG(get_logger(), "[采集尝试] 打开 %s", device_.c_str());
  fd_ = v4l2_->Open(device_);
  if (fd_ < 0) {
    PublishUsbDiagnostics(2, "V4L2 open failed: " + std::string(std::strerror(errno)));
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 30000, "[采集] 无法打开 %s：%s",
      device_.c_str(), std::strerror(errno));
    return false;
  }

  v4l2_capability capability{};
  if (ExecuteIoctl(fd_, VIDIOC_QUERYCAP, &capability) < 0) {
    RCLCPP_ERROR(get_logger(), "[采集] VIDIOC_QUERYCAP 失败：%s", std::strerror(errno));
    ExecuteCloseDevice();
    return false;
  }
  const auto capabilities = capability.capabilities & V4L2_CAP_DEVICE_CAPS ?
    capability.device_caps : capability.capabilities;
  if ((capabilities & V4L2_CAP_VIDEO_CAPTURE) == 0 ||
    (capabilities & V4L2_CAP_STREAMING) == 0)
  {
    RCLCPP_ERROR(get_logger(), "[采集] 设备不支持视频采集和流式传输");
    ExecuteCloseDevice();
    return false;
  }

  if (!ExecuteConfigureDevice() || !ExecuteConfigureControls() || !ExecuteInitializeBuffers() ||
    !ExecuteStartStreaming())
  {
    ExecuteCloseDevice();
    return false;
  }
  return true;
}

bool StereoV4l2DirectNode::ExecuteConfigureDevice()
{
  // 请求拼接图和固定帧率，并严格核对驱动实际接受值。
  v4l2_format format{};
  format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  format.fmt.pix.width = static_cast<uint32_t>(width_);
  format.fmt.pix.height = static_cast<uint32_t>(height_);
  format.fmt.pix.pixelformat = pixel_format_fourcc_;
  format.fmt.pix.field = V4L2_FIELD_NONE;
  if (ExecuteIoctl(fd_, VIDIOC_S_FMT, &format) < 0) {
    RCLCPP_ERROR(get_logger(), "[采集] VIDIOC_S_FMT 失败：%s", std::strerror(errno));
    return false;
  }
  if (format.fmt.pix.width != static_cast<uint32_t>(width_) ||
    format.fmt.pix.height != static_cast<uint32_t>(height_) ||
    format.fmt.pix.pixelformat != pixel_format_fourcc_)
  {
    RCLCPP_ERROR(
      get_logger(), "[采集] 设备返回的格式不匹配：%ux%u fourcc=0x%08x",
      format.fmt.pix.width, format.fmt.pix.height, format.fmt.pix.pixelformat);
    return false;
  }
  bytes_per_line_ = format.fmt.pix.bytesperline;
  if (pixel_format_fourcc_ == V4L2_PIX_FMT_YUYV &&
    bytes_per_line_ < static_cast<uint32_t>(width_ * 2))
  {
    bytes_per_line_ = static_cast<uint32_t>(width_ * 2);
  }

  v4l2_streamparm stream_parameter{};
  stream_parameter.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  stream_parameter.parm.capture.timeperframe.numerator = 1;
  stream_parameter.parm.capture.timeperframe.denominator = static_cast<uint32_t>(fps_);
  if (ExecuteIoctl(fd_, VIDIOC_S_PARM, &stream_parameter) < 0) {
    RCLCPP_ERROR(get_logger(), "[采集] VIDIOC_S_PARM 失败：%s", std::strerror(errno));
    return false;
  }

  const auto numerator = stream_parameter.parm.capture.timeperframe.numerator;
  const auto denominator = stream_parameter.parm.capture.timeperframe.denominator;
  const double actual_fps = numerator == 0 ? 0.0 :
    static_cast<double>(denominator) / static_cast<double>(numerator);
  RCLCPP_INFO(
    get_logger(), "[采集] 已配置 %s：%dx%d %s，实际 %.3f 帧/秒，行步长=%u",
    device_.c_str(), width_, height_, pixel_format_name_.c_str(), actual_fps, bytes_per_line_);
  if (publish_fps_ > 0 && actual_fps < static_cast<double>(publish_fps_)) {
    RCLCPP_ERROR(
      get_logger(), "[采集] 实际采集 %.3f 帧/秒，低于请求发布的 %d 帧/秒",
      actual_fps, publish_fps_);
    return false;
  }
  return actual_fps > 0.0;
}

bool StereoV4l2DirectNode::IsCameraControlEnabled(const char * name) const
{
  return std::find(
    disabled_camera_controls_.begin(), disabled_camera_controls_.end(), name) ==
         disabled_camera_controls_.end();
}

bool StereoV4l2DirectNode::ConfigureCameraControlValue(
  uint32_t control_id, int32_t value,
  const char * name)
{
  if (!IsCameraControlEnabled(name)) {
    RCLCPP_DEBUG(get_logger(), "[控件] 已跳过 %s", name);
    return true;
  }
  return SetCameraControlValue(control_id, value, name);
}

bool StereoV4l2DirectNode::ConfigureOptionalCameraControlValue(
  uint32_t control_id, int32_t value, const char * name)
{
  if (value < 0) {
    return true;
  }
  return ConfigureCameraControlValue(control_id, value, name);
}

bool StereoV4l2DirectNode::SetCameraControlValue(
  uint32_t control_id, int32_t requested_value, const char * name,
  bool report_success)
{
  // 写入前检查设备范围，写入后回读，确保驱动实际采用了目标值。
  v4l2_queryctrl query{};
  query.id = control_id;
  if (ExecuteIoctl(fd_, VIDIOC_QUERYCTRL, &query) < 0 ||
    (query.flags & V4L2_CTRL_FLAG_DISABLED) != 0)
  {
    RCLCPP_ERROR(get_logger(), "[控件] 设备不支持 %s", name);
    return false;
  }
  if (query.step <= 0 || requested_value < query.minimum || requested_value > query.maximum ||
    ((int64_t(requested_value) - query.minimum) % query.step) != 0)
  {
    RCLCPP_ERROR(
      get_logger(), "[控件] %s=%d 超出有效范围 [%d, %d] 或不符合步长 %d",
      name, requested_value, query.minimum, query.maximum, query.step);
    return false;
  }

  v4l2_control control{};
  control.id = control_id;
  control.value = requested_value;
  if (ExecuteIoctl(fd_, VIDIOC_S_CTRL, &control) < 0) {
    RCLCPP_ERROR(
      get_logger(), "[控件] 设置 %s=%d 失败：%s",
      name, requested_value, std::strerror(errno));
    return false;
  }

  control.value = 0;
  if (ExecuteIoctl(fd_, VIDIOC_G_CTRL, &control) < 0) {
    RCLCPP_ERROR(
      get_logger(), "[控件] 回读 %s 失败：%s", name,
      std::strerror(errno));
    return false;
  }
  if (control.value != requested_value) {
    RCLCPP_ERROR(
      get_logger(), "[控件] %s 写入未生效：请求=%d，回读=%d",
      name, requested_value, control.value);
    return false;
  }
  if (report_success) {
    RCLCPP_DEBUG(get_logger(), "[控件] %s=%d", name, control.value);
  }
  return true;
}

bool StereoV4l2DirectNode::ExecuteInitializeSoftwareAutoExposure()
{
  // 将可选的软件上限与设备真实范围相交；上限为 0 时直接采用硬件最大值。
  v4l2_queryctrl query{};
  query.id = V4L2_CID_EXPOSURE_ABSOLUTE;
  if (ExecuteIoctl(fd_, VIDIOC_QUERYCTRL, &query) < 0 ||
    (query.flags & V4L2_CTRL_FLAG_DISABLED) != 0)
  {
    RCLCPP_ERROR(get_logger(), "[曝光] 无法查询设备曝光范围");
    return false;
  }

  try {
    exposure_range_.Configure(
      query.minimum, query.maximum, query.step,
      software_auto_exposure_min_, software_auto_exposure_max_);
    if (!exposure_range_.Contains(exposure_time_absolute_)) {
      throw std::invalid_argument("初始曝光值不在可用的硬件步长网格内");
    }
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_logger(), "[曝光] %s", error.what());
    return false;
  }
  software_auto_exposure_effective_min_ = exposure_range_.Minimum();
  software_auto_exposure_effective_max_ = exposure_range_.Maximum();

  // USB 重连后从 launch 给定的初始值重新收敛，避免沿用固件中的陈旧状态。
  software_auto_exposure_current_ = exposure_time_absolute_;
  software_auto_exposure_frame_counter_ = 0;
  RCLCPP_INFO(
    get_logger(),
    "[曝光] 软件自动曝光已启用：目标亮度=%d，范围=[%d, %d]，初始=%d",
    software_auto_exposure_target_, software_auto_exposure_effective_min_,
    software_auto_exposure_effective_max_, software_auto_exposure_current_);
  return true;
}

bool StereoV4l2DirectNode::ExecuteConfigureControls()
{
  // 格式和帧率设置后再配置控件，防止驱动重新协商时恢复自动模式。
  if (!apply_camera_controls_) {
    RCLCPP_INFO(get_logger(), "[启动] 已跳过 V4L2 相机控件设置");
    return true;
  }

  // 先设置普通图像控件，避免增益和背光补偿的写入扰动最终曝光状态。
  const bool configured = ConfigureCameraControlValue(
    V4L2_CID_AUTO_WHITE_BALANCE,
    white_balance_automatic_ ? 1 : 0, "white_balance_automatic") &&
    ConfigureCameraControlValue(
    V4L2_CID_WHITE_BALANCE_TEMPERATURE,
    white_balance_temperature_, "white_balance_temperature") &&
    ConfigureCameraControlValue(V4L2_CID_BRIGHTNESS, brightness_, "brightness") &&
    ConfigureCameraControlValue(V4L2_CID_CONTRAST, contrast_, "contrast") &&
    ConfigureCameraControlValue(V4L2_CID_SATURATION, saturation_, "saturation") &&
    ConfigureCameraControlValue(V4L2_CID_HUE, hue_, "hue") &&
    ConfigureCameraControlValue(V4L2_CID_GAMMA, gamma_, "gamma") &&
    ConfigureCameraControlValue(V4L2_CID_GAIN, gain_, "gain") &&
    ConfigureCameraControlValue(
    V4L2_CID_POWER_LINE_FREQUENCY, power_line_frequency_, "power_line_frequency") &&
    ConfigureCameraControlValue(V4L2_CID_SHARPNESS, sharpness_, "sharpness") &&
    ConfigureCameraControlValue(
    V4L2_CID_BACKLIGHT_COMPENSATION,
    backlight_compensation_, "backlight_compensation") &&
    ConfigureOptionalCameraControlValue(
    V4L2_CID_FOCUS_AUTO,
    focus_automatic_continuous_, "focus_automatic_continuous") &&
    ConfigureOptionalCameraControlValue(
    V4L2_CID_FOCUS_ABSOLUTE, focus_absolute_, "focus_absolute") &&
    ConfigureOptionalCameraControlValue(
    V4L2_CID_EXPOSURE_AUTO_PRIORITY,
    exposure_dynamic_framerate_, "exposure_dynamic_framerate") &&
    ExecuteConfigureExposureControls();
  if (configured && software_auto_exposure_) {
    return ExecuteInitializeSoftwareAutoExposure();
  }
  return configured;
}

bool StereoV4l2DirectNode::ExecuteConfigureExposureControls()
{
  // 手动模式必须先切换模式再写曝光值，否则部分 UVC 固件会拒绝写入。
  if (auto_exposure_ == V4L2_EXPOSURE_MANUAL) {
    return ConfigureCameraControlValue(
      V4L2_CID_EXPOSURE_AUTO, auto_exposure_, "auto_exposure") &&
           ConfigureCameraControlValue(
      V4L2_CID_EXPOSURE_ABSOLUTE,
      exposure_time_absolute_, "exposure_time_absolute");
  }

  // 自动模式最后启用，确保初始曝光值不会在固件自动曝光之后覆盖其状态。
  return ConfigureCameraControlValue(
    V4L2_CID_EXPOSURE_AUTO, V4L2_EXPOSURE_MANUAL, "auto_exposure") &&
         ConfigureCameraControlValue(
    V4L2_CID_EXPOSURE_ABSOLUTE,
    exposure_time_absolute_, "exposure_time_absolute") &&
         ConfigureCameraControlValue(
    V4L2_CID_EXPOSURE_AUTO, auto_exposure_, "auto_exposure");
}

bool StereoV4l2DirectNode::ExecuteInitializeBuffers()
{
  // 申请多个mmap缓冲以维持内核采集流水线。
  v4l2_requestbuffers request{};
  request.count = static_cast<uint32_t>(buffer_count_);
  request.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  request.memory = V4L2_MEMORY_MMAP;
  if (ExecuteIoctl(fd_, VIDIOC_REQBUFS, &request) < 0 || request.count < 2) {
    RCLCPP_ERROR(get_logger(), "[采集] VIDIOC_REQBUFS 失败或返回的缓冲少于 2 个");
    return false;
  }

  buffers_.resize(request.count);
  for (uint32_t index = 0; index < request.count; ++index) {
    v4l2_buffer buffer{};
    buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buffer.memory = V4L2_MEMORY_MMAP;
    buffer.index = index;
    if (ExecuteIoctl(fd_, VIDIOC_QUERYBUF, &buffer) < 0) {
      RCLCPP_ERROR(get_logger(), "[采集] VIDIOC_QUERYBUF 失败：%s", std::strerror(errno));
      return false;
    }

    buffers_[index].length = buffer.length;
    buffers_[index].start = v4l2_->Map(fd_, buffer.length, buffer.m.offset);
    if (buffers_[index].start == MAP_FAILED) {
      RCLCPP_ERROR(get_logger(), "[采集] mmap 失败：%s", std::strerror(errno));
      return false;
    }
    if (ExecuteIoctl(fd_, VIDIOC_QBUF, &buffer) < 0) {
      RCLCPP_ERROR(get_logger(), "[采集] 首次 VIDIOC_QBUF 失败：%s", std::strerror(errno));
      return false;
    }
  }
  return true;
}

bool StereoV4l2DirectNode::ExecuteStartStreaming()
{
  v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (ExecuteIoctl(fd_, VIDIOC_STREAMON, &type) < 0) {
    RCLCPP_ERROR(get_logger(), "[采集] VIDIOC_STREAMON 失败：%s", std::strerror(errno));
    return false;
  }
  streaming_ = true;
  last_sequence_valid_ = false;
  return true;
}

void StereoV4l2DirectNode::ExecuteCloseDevice()
{
  // 按stream-off、unmap、close顺序释放资源，支持反复重连。
  if (fd_ >= 0 && streaming_) {
    const auto log_streamoff = [this](bool failed, const char * message) {
        if (!rclcpp::ok(get_node_base_interface()->get_context())) {
          // Keep the stop result visible even after ROS logging has shut down.
          const auto now_s = std::chrono::duration<double>(
            std::chrono::system_clock::now().time_since_epoch()).count();
          std::fprintf(stderr, "[%s] [%.6f] %s\n", failed ? "WARN" : "INFO", now_s, message);
        } else if (failed) {
          RCLCPP_WARN(get_logger(), "%s", message);
        } else {
          RCLCPP_INFO(get_logger(), "%s", message);
        }
      };
    log_streamoff(false, "[采集] VIDIOC_STREAMOFF 开始");
    v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    const auto started = SteadyClock::now();
    const int result = ExecuteIoctl(fd_, VIDIOC_STREAMOFF, &type);
    const int error = result < 0 ? errno : 0;
    const auto elapsed_ms = std::chrono::duration<double, std::milli>(
      SteadyClock::now() - started).count();
    char message[256];
    std::snprintf(
      message, sizeof(message), "[采集] VIDIOC_STREAMOFF 结束：返回=%d，errno=%d（%s），耗时=%.3f ms",
      result, error, result < 0 ? std::strerror(error) : "成功", elapsed_ms);
    log_streamoff(result < 0, message);
  }
  streaming_ = false;
  capture_connected_.store(false);
  for (auto & buffer : buffers_) {
    if (buffer.start != MAP_FAILED) {
      v4l2_->Unmap(buffer.start, buffer.length);
      buffer.start = MAP_FAILED;
    }
  }
  buffers_.clear();
  if (fd_ >= 0) {
    v4l2_->Close(fd_);
    fd_ = -1;
  }
}

builtin_interfaces::msg::Time StereoV4l2DirectNode::GetFrameTimestampValue(
  const v4l2_buffer & buffer)
{
  // 将内核CLOCK_MONOTONIC曝光时间映射到ROS时钟，再应用Kalibr相机到IMU时偏。
  const auto ros_now = get_clock()->now();
  const int64_t offset_ns = static_cast<int64_t>(
    std::llround(camera_time_offset_ms_ * 1000000.0));
  const bool is_monotonic =
    (buffer.flags & V4L2_BUF_FLAG_TIMESTAMP_MASK) ==
    V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
  if (!is_monotonic || (buffer.timestamp.tv_sec == 0 && buffer.timestamp.tv_usec == 0)) {
    const rclcpp::Time corrected_time(
      ros_now.nanoseconds() + offset_ns, get_clock()->get_clock_type());
    return static_cast<builtin_interfaces::msg::Time>(corrected_time);
  }

  const int64_t capture_ns =
    static_cast<int64_t>(buffer.timestamp.tv_sec) * 1000000000LL +
    static_cast<int64_t>(buffer.timestamp.tv_usec) * 1000LL;
  const int64_t monotonic_now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
  const rclcpp::Time capture_time(
    ros_now.nanoseconds() - monotonic_now_ns + capture_ns + offset_ns,
    get_clock()->get_clock_type());
  return static_cast<builtin_interfaces::msg::Time>(capture_time);
}

bool StereoV4l2DirectNode::IsFrameValid(const v4l2_buffer & buffer) const
{
  return buffer.index < buffers_.size() && buffers_[buffer.index].start != MAP_FAILED &&
         ValidV4l2Payload(
    buffer, buffers_[buffer.index].length,
    pixel_format_fourcc_, bytes_per_line_, height_);
}

double StereoV4l2DirectNode::GetImageBrightnessValue(const sensor_msgs::msg::Image & image) const
{
  // 仅采样中央区域，减少鱼眼黑边和图像边缘对曝光判断的干扰。
  if (image.data.empty() || image.width == 0 || image.height == 0 || image.step < image.width) {
    return 0.0;
  }
  const std::size_t row_margin = image.height / 8U;
  const std::size_t column_margin = image.width / 8U;
  const std::size_t row_end = image.height - row_margin;
  const std::size_t column_end = image.width - column_margin;
  uint64_t brightness_sum = 0;
  uint64_t sample_count = 0;

  // 每隔 4 个像素采样一次，显著降低闭环计算量且保持稳定的亮度估计。
  for (std::size_t row = row_margin; row < row_end; row += 4U) {
    const std::size_t row_offset = row * image.step;
    for (std::size_t column = column_margin; column < column_end; column += 4U) {
      brightness_sum += image.data[row_offset + column];
      ++sample_count;
    }
  }
  return sample_count == 0 ? 0.0 :
         static_cast<double>(brightness_sum) / static_cast<double>(sample_count);
}

double StereoV4l2DirectNode::GetFrameBrightnessValue(const StereoFrame & frame) const
{
  // 左右目共同参与测光，避免单侧局部明暗导致两目同时过曝或欠曝。
  const double left_brightness = GetImageBrightnessValue(frame.left_image);
  const double right_brightness = GetImageBrightnessValue(frame.right_image);
  return (left_brightness + right_brightness) * 0.5;
}

void StereoV4l2DirectNode::ExecuteUpdateSoftwareAutoExposure(const StereoFrame & frame)
{
  // 按配置的帧间隔更新，避免频繁 ioctl 影响采集吞吐并抑制曝光振荡。
  if (!software_auto_exposure_) {
    return;
  }
  ++software_auto_exposure_frame_counter_;
  if (software_auto_exposure_frame_counter_ %
    static_cast<uint64_t>(software_auto_exposure_update_interval_) != 0U)
  {
    return;
  }

  const double brightness = GetFrameBrightnessValue(frame);
  const double error = static_cast<double>(software_auto_exposure_target_) - brightness;
  if (std::abs(error) <= static_cast<double>(software_auto_exposure_deadband_)) {
    return;
  }

  // 使用阻尼比例控制，并限制单次最多增减一倍，兼顾收敛速度和画面稳定性。
  const double brightness_ratio =
    static_cast<double>(software_auto_exposure_target_) / std::max(brightness, 1.0);
  const double desired_exposure = static_cast<double>(software_auto_exposure_current_) *
    std::pow(brightness_ratio, software_auto_exposure_response_);
  const double limited_exposure = std::clamp(
    desired_exposure,
    static_cast<double>(software_auto_exposure_current_) * 0.5,
    static_cast<double>(software_auto_exposure_current_) * 2.0);
  const int next_exposure = exposure_range_.Next(
    limited_exposure, software_auto_exposure_current_, error > 0.0);
  if (next_exposure == software_auto_exposure_current_) {
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "[曝光] 已到达曝光边界：亮度=%.1f，曝光=%d",
      brightness, software_auto_exposure_current_);
    return;
  }

  if (SetCameraControlValue(
      V4L2_CID_EXPOSURE_ABSOLUTE, next_exposure,
      "exposure_time_absolute", false))
  {
    software_auto_exposure_current_ = next_exposure;
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "[曝光] 亮度=%.1f，曝光=%d",
      brightness, software_auto_exposure_current_);
  }
}

void StereoV4l2DirectNode::ExecuteCaptureLoop()
{
  try {
    ExecuteCaptureLoopBody();
  } catch (const std::exception & error) {
    InvalidateFusionOutput(error.what());
    PublishUsbDiagnostics(2, error.what());
    usb_reconnect_suppressed_.store(true);
    ExecuteCloseDevice();
    RCLCPP_ERROR(get_logger(), "[故障] V4L2 采集线程已停止：%s", error.what());
  }
}

void StereoV4l2DirectNode::ExecuteCaptureLoopBody()
{
  while (running_.load()) {
    if (!ExecuteOpenDevice()) {
      if (usb_stop_on_error_) {
        usb_reconnect_suppressed_.store(true);
        InvalidateFusionOutput("V4L2 open error: automatic reconnect disabled");
        RCLCPP_ERROR(
          get_logger(), "[故障] V4L2 打开失败，采集已停止；检查设备后再启动");
        return;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(reconnect_delay_ms_));
      continue;
    }

    capture_connected_.store(true);
    PublishUsbDiagnostics(0, "V4L2 capture active");
    bool restart_required = false;

    while (running_.load() && !restart_required) {
      pollfd descriptor{};
      descriptor.fd = fd_;
      descriptor.events = POLLIN;
      const int poll_result = v4l2_->Poll(&descriptor, poll_timeout_ms_);
      if (!running_.load()) {break;}
      if (poll_result < 0) {
        const int error = errno;
        if (error == EINTR) {
          continue;
        }
        RCLCPP_WARN(
          get_logger(), "[采集] V4L2 poll 调用失败：errno=%d（%s）", error, std::strerror(error));
        restart_required = true;
        continue;
      }
      if (poll_result == 0) {
        RCLCPP_WARN(
          get_logger(), "[采集] V4L2 poll 超时：%d ms 内没有图像；%s",
          poll_timeout_ms_, usb_stop_on_error_ ? "停止采集" : "准备重新打开设备");
        restart_required = true;
        continue;
      }
      if ((descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
        RCLCPP_WARN(
          get_logger(), "[采集] V4L2 poll 设备异常：revents=0x%04x（POLLERR=%d，POLLHUP=%d，POLLNVAL=%d）；%s",
          static_cast<unsigned int>(static_cast<unsigned short>(descriptor.revents)),
          (descriptor.revents & POLLERR) != 0, (descriptor.revents & POLLHUP) != 0,
          (descriptor.revents & POLLNVAL) != 0,
          usb_stop_on_error_ ? "停止采集" : "准备重新打开设备");
        restart_required = true;
        continue;
      }

      v4l2_buffer buffer{};
      buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
      buffer.memory = V4L2_MEMORY_MMAP;
      if (ExecuteIoctl(fd_, VIDIOC_DQBUF, &buffer) < 0) {
        if (errno == EAGAIN) {
          continue;
        }
        RCLCPP_WARN(get_logger(), "[采集] VIDIOC_DQBUF 失败：%s", std::strerror(errno));
        restart_required = true;
        continue;
      }

      if (last_sequence_valid_ && buffer.sequence > last_sequence_ + 1) {
        v4l2_sequence_drops_ += buffer.sequence - last_sequence_ - 1;
      }
      last_sequence_ = buffer.sequence;
      last_sequence_valid_ = true;

      std::shared_ptr<StereoFrame> frame;
      std::shared_ptr<PendingImageFrame> raw;
      if (IsFrameValid(buffer)) {
        ++v4l2_received_frames_;
        const auto stamp = GetFrameTimestampValue(buffer);
        const auto * source = static_cast<const uint8_t *>(buffers_[buffer.index].start);
        const auto generation = ++frame_generation_;
        if (!software_auto_exposure_ && !ImageDemand()) {
          ++skipped_unsubscribed_images_;
        } else if (software_auto_exposure_ || publish_left_color_) {
          // Read the mmap buffer directly into owned output messages. No raw-frame
          // copy or independent preview queue for a synchronized V4L2 triplet.
          frame = GetStereoFrameValue(source, buffer.bytesused, stamp, generation, bytes_per_line_);
        } else {
          raw = raw_pool_->TryAcquire();
          if (raw) {
            raw->image.assign(source, source + buffer.bytesused);
            raw->stamp = stamp;
            raw->stride = bytes_per_line_;
            raw->generation = generation;
            raw->epoch = output_epoch_.load();
            raw->ready = SteadyClock::now();
          } else {++image_pool_exhausted_;}
        }
      } else {
        ++v4l2_rejected_frames_;
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 30000, "[采集] 丢弃 V4L2 错误帧（flags=0x%x，bytes=%u）；累计数见状态摘要",
          buffer.flags, buffer.bytesused);
      }
      // Only owned pixels survive QBUF. Never wait for DDS with a kernel buffer held.
      if (ExecuteIoctl(fd_, VIDIOC_QBUF, &buffer) < 0) {
        RCLCPP_WARN(get_logger(), "[采集] VIDIOC_QBUF 失败：%s", std::strerror(errno));
        restart_required = true;
        continue;
      }
      if (frame) {
        ExecuteUpdateSoftwareAutoExposure(*frame);
        ExecuteQueueLatestFrame(std::move(frame));
      }
      if (raw) {QueueRawFrame(std::move(raw));}
    }
    capture_connected_.store(false);
    if (restart_required) {PublishUsbDiagnostics(2, "V4L2 stream failure");}

    if (restart_required && usb_stop_on_error_) {
      usb_reconnect_suppressed_.store(true);
      InvalidateFusionOutput("V4L2 stream error: automatic reconnect disabled");
      ExecuteCloseDevice();
      RCLCPP_ERROR(
        get_logger(), "[故障] V4L2 流异常，采集已停止；检查设备后再启动");
      return;
    }
    ExecuteCloseDevice();
    if (running_.load()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(reconnect_delay_ms_));
    }
  }
  ExecuteCloseDevice();
}
}  // namespace stereo_v4l2_camera
