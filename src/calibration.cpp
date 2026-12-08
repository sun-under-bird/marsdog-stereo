// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
#include "stereo_v4l2_camera/calibration.hpp"

#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace stereo_v4l2_camera
{
namespace
{
std::vector<double> Matrix(const YAML::Node & config, const char * name, int rows, int cols)
{
  const auto field = config[name];
  const auto values = field["data"];
  if (!values.IsSequence() || values.size() != static_cast<std::size_t>(rows * cols) ||
    (field["rows"] && field["rows"].as<int>() != rows) ||
    (field["cols"] && field["cols"].as<int>() != cols))
  {
    throw std::runtime_error(std::string("标定矩阵尺寸错误：") + name);
  }
  auto result = values.as<std::vector<double>>();
  for (double value : result) {
    if (!std::isfinite(value)) {
      throw std::runtime_error(std::string("标定矩阵包含非有限数值：") + name);
    }
  }
  return result;
}
}  // namespace

CameraCalibration LoadCameraCalibration(
  const std::string & path, unsigned width, unsigned height, const std::string & frame_id)
{
  CameraCalibration result;
  result.info.width = width;
  result.info.height = height;
  result.info.header.frame_id = frame_id;
  if (path.empty()) {return result;}
  try {
    const auto config = YAML::LoadFile(path);
    if (config["image_width"].as<int64_t>() != width ||
      config["image_height"].as<int64_t>() != height)
    {
      throw std::runtime_error("标定尺寸必须与当前每眼图像一致");
    }
    auto info = result.info;
    info.distortion_model = config["distortion_model"].as<std::string>();
    const int coefficients = info.distortion_model == "plumb_bob" ? 5 :
      (info.distortion_model == "rational_polynomial" ? 8 :
      (info.distortion_model == "equidistant" ? 4 : 0));
    if (!coefficients) {throw std::runtime_error("不支持的标定畸变模型");}
    const auto k = Matrix(config, "camera_matrix", 3, 3);
    const auto r = Matrix(config, "rectification_matrix", 3, 3);
    const auto p = Matrix(config, "projection_matrix", 3, 4);
    info.d = Matrix(config, "distortion_coefficients", 1, coefficients);
    if (k[0] <= 0 || k[4] <= 0 || p[0] <= 0 || p[5] <= 0 ||
      std::abs(k[6]) > 1e-6 || std::abs(k[7]) > 1e-6 || std::abs(k[8] - 1) > 1e-6 ||
      std::abs(p[8]) > 1e-6 || std::abs(p[9]) > 1e-6 ||
      std::abs(p[10] - 1) > 1e-6 || std::abs(p[11]) > 1e-6)
    {
      throw std::runtime_error("标定焦距或齐次坐标无效");
    }
    for (unsigned i = 0; i < 3; ++i) {
      for (unsigned j = 0; j < 3; ++j) {
        double dot = 0;
        for (unsigned n = 0; n < 3; ++n) {
          dot += r[i * 3 + n] * r[j * 3 + n];
        }
        if (std::abs(dot - (i == j ? 1.0 : 0.0)) > 1e-4) {
          throw std::runtime_error("标定校正矩阵不是正交旋转");
        }
      }
    }
    const double determinant = r[0] * (r[4] * r[8] - r[5] * r[7]) -
      r[1] * (r[3] * r[8] - r[5] * r[6]) + r[2] * (r[3] * r[7] - r[4] * r[6]);
    if (std::abs(determinant - 1) > 1e-4) {
      throw std::runtime_error("标定校正矩阵方向无效");
    }
    std::copy(k.begin(), k.end(), info.k.begin());
    std::copy(r.begin(), r.end(), info.r.begin());
    std::copy(p.begin(), p.end(), info.p.begin());
    result.info = std::move(info);
    result.calibrated = true;
  } catch (const std::exception & error) {
    result.error = error.what();
  }
  return result;
}
}  // namespace stereo_v4l2_camera
