// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>

#include <array>
#include <vector>

#include "stereo_v4l2_camera/capture_pipeline.hpp"
#include "stereo_v4l2_camera/left_color_pipeline.hpp"

namespace camera = stereo_v4l2_camera;

TEST(LeftColorRate, Nominal15HzKeepsEveryFrameAcrossEightHoursOfClockRateAndJitter)
{
  camera::SourceFrameRateLimiter limiter(15);
  for (int64_t i = 0; i < 432000; ++i) {
    // Matches the observed ~66.656 ms source period, independent of arrival time.
    EXPECT_TRUE(limiter.Select(1000000000LL + i * 66656000 + (i % 5 - 2) * 10000));
  }
}

TEST(LeftColorRate, Selects15HzFrom30And20HzWithoutTimerPhaseLoss)
{
  for (int fps : {20, 30}) {
    camera::SourceFrameRateLimiter limiter(15);
    unsigned selected = 0;
    for (int64_t i = 0; i < fps * 60; ++i) {
      selected += limiter.Select(1000000000LL + i * 1000000000LL / fps);
    }
    EXPECT_EQ(selected, 900U);
  }
}

TEST(LeftColorRate, GapsDoNotCauseCatchupAndDuplicateOrRegressedFramesAreNotSelected)
{
  camera::SourceFrameRateLimiter limiter(15);
  EXPECT_TRUE(limiter.Select(1000000000));
  EXPECT_FALSE(limiter.Select(1000000000));
  EXPECT_FALSE(limiter.Select(999999999));
  EXPECT_TRUE(limiter.Select(1000000000000));
  EXPECT_FALSE(limiter.Select(1000000000001));
  EXPECT_THROW(limiter.Select(0), std::invalid_argument);
  EXPECT_THROW(camera::SourceFrameRateLimiter(0), std::invalid_argument);
}

TEST(LeftColorPipeline, ConvertsChromaAndSelectsLogicalLeftIncludingPaddingAndSwap)
{
  constexpr unsigned width = 8, height = 2, stride = 20;
  std::vector<uint8_t> source(stride * height, 253), output(4 * height * 3);
  for (unsigned row = 0; row < height; ++row) {
    for (unsigned pair = 0; pair < 4; ++pair) {
      const std::array<uint8_t, 4> values = pair < 2 ?
        std::array<uint8_t, 4>{82, 90, 82, 240} :
      std::array<uint8_t, 4>{41, 240, 41, 110};
      std::copy(values.begin(), values.end(), source.begin() + row * stride + pair * 4);
    }
  }
  const auto original = source;
  std::vector<uint8_t> before_left(8), before_right(8), after_left(8), after_right(8);
  camera::SplitYuyvLuma(
    source.data(), source.size(), width, height, stride, false,
    before_left.data(), before_right.data(), before_left.size());
  for (bool swap : {false, true}) {
    camera::ConvertYuyvLeftToBgr(
      source.data(), source.size(), width, height, stride, swap, output.data(), output.size());
    for (unsigned pixel = 0; pixel < 8; ++pixel) {
      EXPECT_NEAR(output[pixel * 3], swap ? 255 : 0, 2);
      EXPECT_NEAR(output[pixel * 3 + 1], 0, 2);
      EXPECT_NEAR(output[pixel * 3 + 2], swap ? 0 : 255, 2);
    }
  }
  EXPECT_EQ(source, original);
  camera::SplitYuyvLuma(
    source.data(), source.size(), width, height, stride, false,
    after_left.data(), after_right.data(), after_left.size());
  EXPECT_EQ(before_left, after_left);
  EXPECT_EQ(before_right, after_right);
}

TEST(LeftColorPipeline, NeutralBlackWhiteAndOutputBoundary)
{
  const std::array<uint8_t, 16> source{
    16, 128, 235, 128, 82, 90, 82, 240,
    235, 128, 16, 128, 41, 240, 41, 110};
  std::vector<uint8_t> guarded(14, 42);
  camera::ConvertYuyvLeftToBgr(
    source.data(), source.size(), 4, 2, 8, false, guarded.data() + 1, 12);
  EXPECT_EQ(guarded.front(), 42);
  EXPECT_EQ(guarded.back(), 42);
  const std::vector<uint8_t> expected{
    42, 0, 0, 0, 255, 255, 255, 255, 255, 255, 0, 0, 0, 42};
  EXPECT_EQ(guarded, expected);
}

TEST(LeftColorPipeline, RejectsInvalidBuffersBeforeWriting)
{
  std::vector<uint8_t> source(32), output(24, 42);
  for (const auto & dimensions : std::vector<std::array<unsigned, 5>>{
    {31, 8, 2, 16, 24}, {32, 8, 2, 16, 23}, {32, 6, 2, 16, 24},
    {32, 8, 2, 15, 24}, {32, 8, 0, 16, 24}})
  {
    EXPECT_THROW(
      camera::ConvertYuyvLeftToBgr(
        source.data(), dimensions[0], dimensions[1], dimensions[2], dimensions[3],
        false, output.data(), dimensions[4]), std::invalid_argument);
  }
  EXPECT_THROW(
    camera::ConvertYuyvLeftToBgr(nullptr, 32, 8, 2, 16, false, output.data(), 24),
    std::invalid_argument);
  EXPECT_THROW(
    camera::ConvertYuyvLeftToBgr(source.data(), 32, 8, 2, 16, false, nullptr, 24),
    std::invalid_argument);
  EXPECT_EQ(output, std::vector<uint8_t>(24, 42));
}
