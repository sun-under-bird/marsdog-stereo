// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
#ifndef STEREO_V4L2_CAMERA__DIAGNOSTIC_TEXT_HPP_
#define STEREO_V4L2_CAMERA__DIAGNOSTIC_TEXT_HPP_

#include <chrono>
#include <string>
#include <utility>

namespace stereo_v4l2_camera
{
// Machine-facing diagnostics retain their existing text and keys. Translate only
// the terminal summary and the additive message_zh field; keep unknown detail.
inline std::string DiagnosticTextZh(const std::string & message)
{
  const std::pair<const char *, const char *> phrases[] = {
    {"IMU gap; debug", "IMU 存在采样缺口；当前继续诊断采集，尚不满足惯性融合要求"},
    {"IMU gap:", "IMU 采样缺口超限，已锁止图像/IMU；排查后重启驱动并重置融合状态"},
    {"IMU timestamp regressed", "IMU 时间倒退或超出图像时间窗口，本批数据被拒收"},
    {"IMU timestamp repeated", "IMU 同一时间戳对应不同测量值，本批数据被拒收"},
    {"exact duplicate IMU", "已跳过完全重复的 IMU 样本，其余样本和图像继续发布；厂家原文完整保留"},
    {"no IMU samples", "厂家数据中没有 IMU 样本，本批数据被拒收"},
    {"vendor frame timestamp/frame counter", "厂家图像时间或帧号未递增，本批数据被拒收"},
    {"invalid frame timestamp or zero exposure", "图像时间无效或曝光为零，本批数据被拒收"},
    {"USB host clock/arrival discontinuity", "主机时钟/USB 到达时间跳变超过 500 毫秒，已锁止融合输出"},
    {"USB clock observation regressed", "USB 时钟观测倒退，已锁止融合输出"},
    {"USB clock rate exceeds", "USB 时钟漂移超过 ±1000 ppm，已锁止融合输出"},
    {"mapped ", "映射后的时间越界或倒退，已锁止融合输出"},
    {"telemetry", "IMU 发布流水线溢出或异常，已锁止融合输出"},
    {"USB disconnected", "USB 已断开；需重启驱动并重置融合状态"},
    {"invalid vendor frame header", "厂家元数据帧头无效，保留原文并拒收图像/IMU"},
    {"missing NUL terminator", "厂家元数据终止符或填充区损坏，保留十六进制原始块"},
    {"vendor metadata is not ASCII", "厂家元数据含非 ASCII 字节，保留十六进制原始块"},
    {"valid device timestamps", "设备时间检查通过；标定、外参及实际同步仍需验证"},
    {"images/raw metadata only", "发布图像和原始数据；标准 SI IMU 已关闭"},
    {"V4L2 capture active", "V4L2 正在采集"},
    {"V4L2 open failed", "V4L2 无法打开设备；检查设备路径、访问权限和占用情况"},
    {"V4L2 stream failure", "V4L2 采集发生异常，设备已关闭"},
    {"waiting for", "等待相机数据"},
    {"V4L2 open error", "V4L2 打开失败，已停止自动重连"},
    {"V4L2 stream error", "V4L2 采集失败，已停止自动重连"},
    {"USB error:", "USB 发生故障，已停止自动重连；检查设备后再启动"},
  };
  for (const auto & phrase : phrases) {
    if (message.find(phrase.first) == 0) {return phrase.second;}
  }
  return "详细原因：" + message;
}

// First error is immediate; a flood of different bad frames cannot flood the console.
class FaultLogGate
{
public:
  bool ShouldLog(std::chrono::steady_clock::time_point now)
  {
    if (!seen_ || now - last_ >= std::chrono::seconds(30)) {
      seen_ = true;
      last_ = now;
      return true;
    }
    return false;
  }

private:
  bool seen_{false};
  std::chrono::steady_clock::time_point last_{};
};
}  // namespace stereo_v4l2_camera
#endif  // STEREO_V4L2_CAMERA__DIAGNOSTIC_TEXT_HPP_
