// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <unistd.h>
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <vector>

#include "stereo_v4l2_camera/calibration.hpp"
#include "stereo_v4l2_camera/capture_pipeline.hpp"
#include "stereo_v4l2_camera/diagnostic_text.hpp"
#include "stereo_v4l2_camera/vendor_metadata.hpp"
#include "stereo_v4l2_camera/v4l2_support.hpp"

namespace camera = stereo_v4l2_camera;
namespace
{
const char * calibration_yaml =
  R"(
image_width: 640
image_height: 480
distortion_model: plumb_bob
camera_matrix: {rows: 3, cols: 3, data: [400, 0, 320, 0, 400, 240, 0, 0, 1]}
distortion_coefficients: {rows: 1, cols: 5, data: [0, 0, 0, 0, 0]}
rectification_matrix: {rows: 3, cols: 3, data: [1, 0, 0, 0, 1, 0, 0, 0, 1]}
projection_matrix: {rows: 3, cols: 4, data: [400, 0, 320, -40, 0, 400, 240, 0, 0, 0, 1, 0]}
)";

struct CalibrationFile
{
  CalibrationFile()
  {
    char path[] = "/tmp/camera_calibration_XXXXXX";
    const int fd = mkstemp(path);
    if (fd < 0) {throw std::runtime_error("cannot create test calibration");}
    close(fd);
    name = path;
  }
  ~CalibrationFile() {unlink(name.c_str());}
  void Write(const YAML::Node & node) {std::ofstream(name) << node;}
  std::string name;
};
}  // namespace

TEST(CameraCalibration, ValidModelsAndStereoProjectionSurvive)
{
  CalibrationFile file;
  for (const auto & model : std::vector<std::pair<std::string, int>>{
    {"plumb_bob", 5}, {"rational_polynomial", 8}, {"equidistant", 4}})
  {
    auto yaml = YAML::Load(calibration_yaml);
    yaml["distortion_model"] = model.first;
    yaml["distortion_coefficients"]["cols"] = model.second;
    yaml["distortion_coefficients"]["data"] = std::vector<double>(model.second, 0);
    file.Write(yaml);
    const auto result = camera::LoadCameraCalibration(file.name, 640, 480, "left");
    EXPECT_TRUE(result.calibrated) << result.error;
    EXPECT_EQ(result.info.k[0], 400);
    EXPECT_EQ(result.info.p[3], -40);
    EXPECT_EQ(result.info.d.size(), model.second);
  }
}

TEST(CameraCalibration, LateParseFailureAndInvalidGeometryFullyRollBack)
{
  CalibrationFile file;
  for (int variant = 0; variant < 9; ++variant) {
    auto yaml = YAML::Load(calibration_yaml);
    switch (variant) {
      case 0: yaml["projection_matrix"]["data"][11] = "broken"; break;
      case 1: yaml["camera_matrix"]["data"][0] = ".nan"; break;
      case 2: yaml["image_width"] = 1280; break;
      case 3: yaml["rectification_matrix"]["data"][0] = 2; break;
      case 4: yaml["camera_matrix"]["rows"] = 9; break;
      case 5: yaml["projection_matrix"]["data"][0] = -1; break;
      case 6: yaml["distortion_coefficients"]["data"][2] = ".inf"; break;
      case 7: yaml["rectification_matrix"]["data"][0] = -1; break;
      case 8: yaml["distortion_model"] = "unknown"; break;
    }
    file.Write(yaml);
    const auto result = camera::LoadCameraCalibration(file.name, 640, 480, "left");
    EXPECT_FALSE(result.calibrated) << variant;
    EXPECT_FALSE(result.error.empty());
    EXPECT_EQ(result.info.width, 640U);
    EXPECT_EQ(result.info.height, 480U);
    EXPECT_EQ(result.info.header.frame_id, "left");
    EXPECT_TRUE(result.info.d.empty());
    for (auto value : result.info.k) {
      EXPECT_EQ(value, 0);
    }
    for (auto value : result.info.r) {
      EXPECT_EQ(value, 0);
    }
    for (auto value : result.info.p) {
      EXPECT_EQ(value, 0);
    }
  }
}

TEST(CameraCalibration, EmptyAndMissingFilesStayUncalibrated)
{
  EXPECT_FALSE(camera::LoadCameraCalibration("", 640, 480, "left").calibrated);
  const auto result = camera::LoadCameraCalibration("/nonexistent/camera.yaml", 640, 480, "left");
  EXPECT_FALSE(result.calibrated);
  EXPECT_FALSE(result.error.empty());
  EXPECT_EQ(result.info.k[0], 0);
}

TEST(V4l2Payload, ErrorFlagsAndShortOrOversizePayloadsNeverPass)
{
  v4l2_buffer buffer{};
  buffer.bytesused = 128;
  EXPECT_TRUE(camera::ValidV4l2Payload(buffer, 128, V4L2_PIX_FMT_YUYV, 16, 8));
  buffer.flags = V4L2_BUF_FLAG_ERROR;
  EXPECT_FALSE(camera::ValidV4l2Payload(buffer, 128, V4L2_PIX_FMT_YUYV, 16, 8));
  EXPECT_FALSE(camera::ValidV4l2Payload(buffer, 128, V4L2_PIX_FMT_MJPEG, 0, 8));
  buffer.flags = 0;
  buffer.bytesused = 127;
  EXPECT_FALSE(camera::ValidV4l2Payload(buffer, 128, V4L2_PIX_FMT_YUYV, 16, 8));
  EXPECT_TRUE(camera::ValidV4l2Payload(buffer, 128, V4L2_PIX_FMT_MJPEG, 0, 8));
  EXPECT_FALSE(camera::ValidV4l2Payload(buffer, 126, V4L2_PIX_FMT_MJPEG, 0, 8));
  buffer.bytesused = 33 * 1024 * 1024;
  EXPECT_FALSE(camera::ValidV4l2Payload(buffer, buffer.bytesused, V4L2_PIX_FMT_MJPEG, 0, 8));
}

TEST(ExposureRange, QuantizesToHardwareOriginAndMakesProgress)
{
  camera::ExposureRange range;
  range.Configure(10, 1000, 10, 10, 0);
  EXPECT_EQ(range.Next(100 * std::pow(105.0 / 70, 0.25), 100, true), 110);
  EXPECT_EQ(range.Next(100.1, 100, true), 110);
  EXPECT_EQ(range.Next(99.9, 100, false), 90);
  EXPECT_EQ(range.Next(2000, 1000, true), 1000);
  EXPECT_EQ(range.Next(0, 10, false), 10);
  range.Configure(3, 103, 10, 12, 99);
  EXPECT_EQ(range.Minimum(), 13);
  EXPECT_EQ(range.Maximum(), 93);
  for (int i = 0; i < 200; ++i) {
    EXPECT_TRUE(range.Contains(range.Next(i, 53, i > 53)));
  }
  EXPECT_THROW(range.Configure(10, 100, 0, 10, 0), std::invalid_argument);
  EXPECT_THROW(range.Configure(3, 103, 10, 4, 12), std::invalid_argument);
}

TEST(RawMetadata, MalformedHeaderIsPreservedAndBinaryBlockIsReversible)
{
  std::vector<uint8_t> bytes(2048, 0);
  const std::string text = "$XID-1 expTime-1 PTS-1.000000 $\n";
  std::copy(text.begin(), text.end(), bytes.begin());
  EXPECT_EQ(camera::RawMetadataText(bytes.data(), bytes.size()), text);
  EXPECT_THROW(camera::ParseVendorMetadata(bytes.data(), bytes.size()), std::runtime_error);
  bytes.back() = 0xff;
  const auto raw = camera::RawMetadataText(bytes.data(), bytes.size());
  const std::string prefix = "U2SC132_RAW_HEX:";
  ASSERT_EQ(raw.substr(0, prefix.size()), prefix);
  ASSERT_EQ(raw.size(), prefix.size() + bytes.size() * 2);
  for (std::size_t i = 0; i < bytes.size(); ++i) {
    EXPECT_EQ(std::stoul(raw.substr(prefix.size() + i * 2, 2), nullptr, 16), bytes[i]);
  }
}

TEST(CameraLogging, ImmediateFaultAndBoundedRepetition)
{
  camera::FaultLogGate gate;
  const auto t = std::chrono::steady_clock::now();
  EXPECT_TRUE(gate.ShouldLog(t));
  for (int i = 1; i < 30000; ++i) {
    EXPECT_FALSE(gate.ShouldLog(t + std::chrono::milliseconds(i)));
  }
  EXPECT_TRUE(gate.ShouldLog(t + std::chrono::seconds(30)));
  EXPECT_NE(camera::DiagnosticTextZh("IMU gap: publishing stopped").find("锁止"), std::string::npos);
  EXPECT_NE(camera::DiagnosticTextZh("unknown detail").find("unknown detail"), std::string::npos);
}

TEST(LumaVectorization, AllTailsStridesSwapsAndUnalignedBuffersMatchOriginalBytes)
{
  for (unsigned half = 1; half <= 65; ++half) {
    for (unsigned padding : {0, 1, 17}) {
      const unsigned stride = half * 4 + padding;
      std::vector<uint8_t> source(stride * 3 + 1);
      for (std::size_t i = 0; i < source.size(); ++i) {
        source[i] = (i * 79 + 5) % 256;
      }
      for (bool swap : {false, true}) {
        std::vector<uint8_t> left(half * 3 + 2, 42), right(left);
        camera::SplitYuyvLuma(
          source.data() + 1, source.size() - 1, half * 2, 3,
          stride, swap, left.data() + 1, right.data() + 1, half * 3);
        EXPECT_EQ(left.front(), 42); EXPECT_EQ(left.back(), 42);
        EXPECT_EQ(right.front(), 42); EXPECT_EQ(right.back(), 42);
        for (unsigned row = 0; row < 3; ++row) {
          for (unsigned col = 0; col < half; ++col) {
            EXPECT_EQ(
              left[1 + row * half + col],
              source[1 + row * stride + (col + (swap ? half : 0)) * 2]);
            EXPECT_EQ(
              right[1 + row * half + col],
              source[1 + row * stride + (col + (swap ? 0 : half)) * 2]);
          }
        }
      }
    }
  }
}
