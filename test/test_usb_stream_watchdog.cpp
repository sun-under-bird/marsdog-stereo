// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include "stereo_v4l2_camera/usb_stream_watchdog.hpp"

using Watchdog = stereo_v4l2_camera::UsbStreamWatchdog;
using namespace std::chrono_literals;

TEST(UsbStreamWatchdog, StartupGraceDoesNotRelaxSteadyStateTimeout)
{
  const auto start = Watchdog::Clock::time_point{};
  Watchdog watchdog(start, 15000, 3000);
  EXPECT_EQ(watchdog.Failure(start + 10s), nullptr);
  watchdog.Payload(start + 10s);
  watchdog.Frame(start + 10s);
  EXPECT_EQ(watchdog.Failure(start + 13s), nullptr);
  EXPECT_STREQ(watchdog.Failure(start + 13001ms), "USB payload idle timeout");
}

TEST(UsbStreamWatchdog, PartialOrMalformedPayloadsCannotExtendStartup)
{
  const auto start = Watchdog::Clock::time_point{};
  Watchdog watchdog(start, 3000, 3000);
  watchdog.Payload(start + 4s);
  EXPECT_STREQ(watchdog.Failure(start + 4s), "USB startup timeout: no complete frame");
}

TEST(UsbStreamWatchdog, PayloadsWithoutCompleteFramesCannotKeepAStreamAlive)
{
  const auto start = Watchdog::Clock::time_point{};
  Watchdog watchdog(start, 3000, 3000);
  watchdog.Payload(start);
  watchdog.Frame(start);
  watchdog.Payload(start + 4s);
  EXPECT_STREQ(watchdog.Failure(start + 4s), "USB complete-frame idle timeout");
}

TEST(UsbStreamWatchdog, CompleteFramesRefreshReceiptWithoutCheckingFusion)
{
  const auto start = Watchdog::Clock::time_point{};
  Watchdog watchdog(start, 3000, 3000);
  for (int i = 0; i < 10; ++i) {
    watchdog.Payload(start + i * 1s);
    watchdog.Frame(start + i * 1s);
    EXPECT_EQ(watchdog.Failure(start + i * 1s), nullptr);
  }
}
