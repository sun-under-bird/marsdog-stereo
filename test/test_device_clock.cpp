// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>

#include "stereo_v4l2_camera/device_clock.hpp"

namespace camera = stereo_v4l2_camera;

TEST(DeviceClockSync, EightHoursOfSkewAndArrivalJitterStayBoundedWithNoReordering)
{
  camera::DeviceClockMapper fixed, corrected(true);
  constexpr int64_t epoch = 1793424040000000000LL;
  int64_t last_image = 0, last_imu = 0;
  for (int64_t i = 0; i < 432000; ++i) {
    const int64_t host_elapsed = i * 1000000000LL / 15;
    const int64_t pts = 60000000 + std::llround(host_elapsed / 1000.L * 1.0000234L);
    const int64_t jitter = ((i * 7919) % 4000) * 1000 + (i % 97 == 0 ? 20000000 : 0);
    const auto host = epoch + host_elapsed + jitter;
    fixed.ObserveFrame(pts, pts + 28500, host);
    corrected.ObserveFrame(pts, pts + 28500, host);
    const auto image = corrected.Map(pts);
    const auto imu = corrected.Map(pts + 28500);
    EXPECT_GT(image, last_image);
    EXPECT_GT(corrected.Map(pts + 1500), last_imu);
    EXPECT_NEAR(imu - image, 28500000 * (1 + corrected.RatePpm() / 1e6), 2);
    if (i > 1800) {
      EXPECT_LT(std::abs(image + 28500000 - (epoch + host_elapsed)), 3000000);
    }
    last_image = image;
    last_imu = imu;
  }
  EXPECT_NEAR(corrected.RatePpm(), -23.4, 1.0);
  EXPECT_EQ(corrected.Points(), 120U);
  EXPECT_GT(corrected.Updates(), 28000U);
  EXPECT_EQ(fixed.Updates(), 0U);
  EXPECT_GT(
    fixed.Map(60000000 + std::llround(28799.L * 1000000 * 1.0000234L)) -
    corrected.Map(60000000 + std::llround(28799.L * 1000000 * 1.0000234L)), 600000000);
}

TEST(DeviceClockSync, SameSnapshotAndRejectedCandidateDoNotRewritePublishedHistory)
{
  camera::DeviceClockMapper mapper(true);
  for (int64_t i = 0; i < 3000; ++i) {
    mapper.ObserveFrame(
      1000000 + i * 66666, 1028500 + i * 66666,
      10000000000LL + i * 66666000);
  }
  auto candidate = mapper;
  const auto stamp = mapper.Map(200000000);
  candidate.ObserveFrame(201000000, 201028500, 210000000000LL);
  EXPECT_EQ(mapper.Map(200000000), stamp);
  EXPECT_LT(mapper.Map(199999999), mapper.Map(200000000));
  EXPECT_THROW(mapper.Map(0), std::runtime_error);
}

TEST(DeviceClockSync, RejectsRegressedObservationsAndLargeHostClockSteps)
{
  camera::DeviceClockMapper mapper(true);
  mapper.ObserveFrame(1000000, 1028500, 10000000000LL);
  auto candidate = mapper;
  EXPECT_THROW(candidate.ObserveFrame(999999, 1028499, 10066666000LL), std::runtime_error);
  candidate = mapper;
  EXPECT_THROW(candidate.ObserveFrame(1066666, 1095166, 9999999999LL), std::runtime_error);
  candidate = mapper;
  EXPECT_THROW(candidate.ObserveFrame(1066666, 1095166, 11066666000LL), std::runtime_error);
  EXPECT_EQ(mapper.Map(1028500), 10000000000LL);
}

TEST(DeviceClockSync, FixedOffsetDefaultRemainsExactAndChecksOverflow)
{
  camera::DeviceClockMapper mapper;
  EXPECT_THROW(mapper.Map(1), std::runtime_error);
  mapper.ObserveFrame(1000000, 1028500, 10000000000LL);
  mapper.ObserveFrame(1066666, 1095166, 10066700000LL);
  EXPECT_EQ(mapper.Map(1000000), 9971500000LL);
  EXPECT_EQ(mapper.Map(1095166), 10066666000LL);
  EXPECT_THROW(mapper.Map(std::numeric_limits<int64_t>::max()), std::runtime_error);
}
