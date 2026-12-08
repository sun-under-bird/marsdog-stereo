// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
#include "stereo_v4l2_camera/usb_camera.hpp"
#include "stereo_v4l2_camera/vendor_metadata.hpp"

#include <chrono>
#include <csignal>
#include <iostream>
#include <string>

namespace
{
volatile std::sig_atomic_t interrupted = 0;
void Stop(int) {interrupted = 1;}
}

// Explicit hardware inspection utility, never registered as an automated test.
int main(int argc, char ** argv)
{
  std::signal(SIGINT, Stop);
  std::signal(SIGTERM, Stop);
  try {
    stereo_v4l2_camera::UsbCameraConfig config;
    const std::string format = argc > 1 ? argv[1] : "MJPEG";
    if (format != "MJPEG" && format != "YUYV") {
      throw std::runtime_error("用法： u2sc132_usb_probe [MJPEG|YUYV] [frame_count]");
    }
    config.mjpeg = format == "MJPEG";
    const int requested = argc > 2 ? std::stoi(argv[2]) : 30;
    if (requested <= 0 || requested > 1000) {
      throw std::runtime_error("帧数必须在 1～1000 内");
    }
    stereo_v4l2_camera::UsbCamera camera;
    camera.Open(config);
    stereo_v4l2_camera::VendorPayloadAssembler assembler;
    stereo_v4l2_camera::VendorTimeline timeline;
    timeline.check_imu = true;
    timeline.stop_on_imu_gap = false;
    unsigned frames = 0, imu = 0, rejected = 0;
    const auto begin = std::chrono::steady_clock::now();
    while (!interrupted && frames < static_cast<unsigned>(requested) &&
      std::chrono::steady_clock::now() - begin < std::chrono::seconds(30))
    {
      const auto & payload = camera.ReadPayload();
      if (payload.empty()) {continue;}
      try {
        const auto host_ns = camera.LastPayloadHostNs();
        auto frame = assembler.Feed(payload.data(), payload.size(), host_ns);
        if (!frame) {continue;}
        const auto metadata = stereo_v4l2_camera::ParseVendorMetadata(
          frame->metadata.data(), frame->metadata_size);
        const auto validity = timeline.Check(metadata);
        ++frames;
        imu += metadata.samples.size();
        if (!validity.accepted) {++rejected;}
        std::cout << "[采集] 帧号=" << metadata.frame_id << " 时间微秒=" << metadata.timestamp_us <<
          " 曝光微秒=" << metadata.exposure_us << " IMU样本=" << metadata.samples.size() <<
          " 图像字节=" << frame->image.size() << " 校验通过=" << validity.accepted <<
          " IMU缺口=" << validity.imu_gap << " 原因=" << validity.reason << std::endl;
      } catch (const std::exception & error) {
        ++rejected;
        std::cerr << "[坏包] " << error.what() << std::endl;
      }
    }
    camera.Close();
    if (camera.CloseError() < 0) {
      throw std::runtime_error("USB 停流或释放失败；检查设备后再启动");
    }
    const double elapsed =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
    std::cout << "[汇总] 格式=" << format << " 帧数=" << frames << " IMU样本=" << imu <<
      " 拒收=" << rejected << " 时长秒=" << elapsed << " 帧率=" << frames / elapsed <<
      std::endl;
    return frames == static_cast<unsigned>(requested) ? 0 : 1;
  } catch (const std::exception & error) {
    std::cerr << "[故障] " << error.what() << std::endl;
    return 1;
  }
}
