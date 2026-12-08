// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
// Standalone microbenchmark; no ROS initialization, USB or camera access.
#include <chrono>
#include <cstdint>
#include <iostream>
#include <vector>
#include "stereo_v4l2_camera/capture_pipeline.hpp"

using Split = void (*)(const uint8_t *, uint32_t, uint32_t, uint8_t *, uint8_t *);

// Exact pre-optimization scalar inner loop, compiled with the same optimization.
__attribute__((noinline)) void Baseline(
  const uint8_t * source, uint32_t width, uint32_t height, uint8_t * left, uint8_t * right)
{
  const auto half = width / 2;
  for (uint32_t row = 0; row < height; ++row) {
    const auto * first = source + std::size_t(row) * width * 2;
    const auto * second = first + std::size_t(half) * 2;
    auto * l = left + std::size_t(row) * half;
    auto * r = right + std::size_t(row) * half;
    for (uint32_t col = 0; col < half; ++col) {
      l[col] = first[col * 2];
      r[col] = second[col * 2];
    }
  }
}

__attribute__((noinline)) void Optimized(
  const uint8_t * source, uint32_t width, uint32_t height, uint8_t * left, uint8_t * right)
{
  stereo_v4l2_camera::SplitYuyvLuma(
    source, std::size_t(width) * height * 2,
    width, height, width * 2, false, left, right, std::size_t(width / 2) * height);
}

int main()
{
  for (auto width : {1280U, 2560U}) {
    const auto height = width * 3 / 8;
    std::vector<uint8_t> source(width * height * 2), left(width * height / 2), right(left);
    for (std::size_t i = 0; i < source.size(); ++i) {
      source[i] = (i * 79 + 31) % 256;
    }
    Baseline(source.data(), width, height, left.data(), right.data());
    const auto expected_left = left, expected_right = right;
    Optimized(source.data(), width, height, left.data(), right.data());
    if (left != expected_left || right != expected_right) {return 1;}
    double times[2]{};
    const Split functions[]{Baseline, Optimized};
    for (unsigned trial = 0; trial < 8; ++trial) {
      for (unsigned order = 0; order < 2; ++order) {
        const unsigned which = (trial + order) % 2;
        const auto start = std::chrono::steady_clock::now();
        for (unsigned i = 0; i < 200; ++i) {
          functions[which](source.data(), width, height, left.data(), right.data());
        }
        times[which] += std::chrono::duration<double, std::micro>(
          std::chrono::steady_clock::now() - start).count() / 1600;
      }
    }
    std::cout << width << 'x' << height << " baseline_us=" << times[0] <<
      " optimized_us=" << times[1] << " speedup=" << times[0] / times[1] <<
      " checksum=" << unsigned(left.front()) + right.back() << '\n';
  }
}
