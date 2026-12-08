// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include "stereo_v4l2_camera/usb_camera.hpp"

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <deque>
#include <future>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace camera = stereo_v4l2_camera;

namespace
{
// Linker wrappers keep even deliberately synthetic handles away from libusb I/O.
std::vector<std::string> calls;
int stop_result = 0, release_result = 0, released_interface = -1;
unsigned stopped_endpoint = 0, callbacks_at_stop = 0;
std::atomic<unsigned> cancelled_callbacks{0};

class FakeCancellation : public camera::UsbTransferApi
{
public:
  bool stall{false};
  std::atomic<bool> block_submit{false};
  std::atomic<bool> submit_entered{false};
  int Submit(libusb_transfer *) noexcept override
  {
    submit_entered.store(true);
    while (block_submit.load()) {std::this_thread::sleep_for(std::chrono::milliseconds(1));}
    return 0;
  }
  int Cancel(libusb_transfer * transfer) noexcept override
  {
    if (stall) {return LIBUSB_ERROR_IO;}
    std::lock_guard<std::mutex> lock(mutex);
    cancelled.push_back(transfer);
    return 0;
  }
  int HandleEvents(libusb_context *) noexcept override
  {
    libusb_transfer * transfer = nullptr;
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (!cancelled.empty()) {transfer = cancelled.front(); cancelled.pop_front();}
    }
    if (transfer) {
      transfer->status = LIBUSB_TRANSFER_CANCELLED;
      transfer->actual_length = 0;
      transfer->callback(transfer);
      ++cancelled_callbacks;
    } else {std::this_thread::sleep_for(std::chrono::milliseconds(1));}
    return 0;
  }

private:
  std::mutex mutex;
  std::deque<libusb_transfer *> cancelled;
};

class UsbCameraClose : public ::testing::Test
{
protected:
  void SetUp() override
  {
    calls.clear(); stop_result = 0; release_result = 0; released_interface = -1;
    stopped_endpoint = 0; callbacks_at_stop = 0; cancelled_callbacks.store(0);
  }
};
}  // namespace

extern "C"
{
int __wrap_libusb_clear_halt(libusb_device_handle *, unsigned char endpoint)
{
  calls.push_back("stop"); stopped_endpoint = endpoint;
  callbacks_at_stop = cancelled_callbacks.load();
  return stop_result;
}
int __wrap_libusb_release_interface(libusb_device_handle *, int interface_number)
{
  calls.push_back("release"); released_interface = interface_number;
  return release_result;
}
void __wrap_libusb_close(libusb_device_handle *) {calls.push_back("close");}
void __wrap_libusb_exit(libusb_context *) {calls.push_back("exit");}
int __wrap_libusb_init(libusb_context **)
{
  calls.push_back("unexpected_init"); return LIBUSB_ERROR_OTHER;
}
}

namespace stereo_v4l2_camera
{
struct UsbCameraTestPeer
{
  static void SetSession(UsbCamera & source, bool committed, bool claimed = true)
  {
    source.context_ = reinterpret_cast<libusb_context *>(uintptr_t{1});
    source.handle_ = reinterpret_cast<libusb_device_handle *>(uintptr_t{2});
    source.interface_ = 1;
    source.endpoint_ = 0x83;
    source.claimed_ = claimed;
    source.stream_committed_ = committed;
  }
  static std::shared_ptr<FakeCancellation> AddReceiver(
    UsbCamera & source, bool stall = false, bool block_initial_submit = false)
  {
    auto api = std::make_shared<FakeCancellation>();
    api->stall = stall;
    api->block_submit.store(block_initial_submit);
    source.shutdown_timeout_ms_ = stall || block_initial_submit ? 20 : 1000;
    source.receiver_ = std::make_unique<AsyncUsbReceiver>(
      source.context_, source.handle_, source.endpoint_, 512, 2, 2,
      api, !block_initial_submit);
    if (block_initial_submit) {source.receiver_->StartAsync();}
    return api;
  }
  static void Disconnected(UsbCamera & source) {source.device_disconnected_ = true;}
};
}  // namespace stereo_v4l2_camera

TEST_F(UsbCameraClose, UnopenedCloseDoesNotIssueUsbRequests)
{
  camera::UsbCamera source;
  source.Close(); source.Close();
  EXPECT_TRUE(calls.empty());
  EXPECT_EQ(source.CloseError(), 0);
}

TEST_F(UsbCameraClose, CommittedBulkStreamStopsBeforeReleaseAndOnlyOnce)
{
  camera::UsbCamera source;
  camera::UsbCameraTestPeer::SetSession(source, true);
  source.Close(); source.Close();
  EXPECT_EQ(calls, (std::vector<std::string>{"stop", "release", "close", "exit"}));
  EXPECT_EQ(stopped_endpoint, 0x83U);
  EXPECT_EQ(released_interface, 1);
  EXPECT_EQ(source.CloseError(), 0);
}

TEST_F(UsbCameraClose, PendingCallbacksDrainBeforeDeviceStop)
{
  camera::UsbCamera source;
  camera::UsbCameraTestPeer::SetSession(source, true);
  camera::UsbCameraTestPeer::AddReceiver(source);
  source.Close();
  EXPECT_EQ(callbacks_at_stop, 2U);
  EXPECT_EQ(calls, (std::vector<std::string>{"stop", "release", "close", "exit"}));
}

TEST_F(UsbCameraClose, UncommittedSessionReleasesWithoutStoppingEndpoint)
{
  camera::UsbCamera source;
  camera::UsbCameraTestPeer::SetSession(source, false);
  source.Close();
  EXPECT_EQ(calls, (std::vector<std::string>{"release", "close", "exit"}));
}

TEST_F(UsbCameraClose, UnclaimedHandleClosesWithoutInterfaceRequests)
{
  camera::UsbCamera source;
  camera::UsbCameraTestPeer::SetSession(source, false, false);
  source.Close();
  EXPECT_EQ(calls, (std::vector<std::string>{"close", "exit"}));
}

TEST_F(UsbCameraClose, StopFailureStillReleasesResourcesAndPreventsReopen)
{
  camera::UsbCamera source;
  camera::UsbCameraTestPeer::SetSession(source, true);
  stop_result = LIBUSB_ERROR_IO;
  release_result = LIBUSB_ERROR_NO_DEVICE;
  source.Close(); source.Close();
  EXPECT_EQ(source.CloseError(), LIBUSB_ERROR_IO);
  EXPECT_EQ(source.CloseReport().endpoint_error, LIBUSB_ERROR_IO);
  EXPECT_EQ(source.CloseReport().release_error, LIBUSB_ERROR_NO_DEVICE);
  EXPECT_THROW(source.Open(camera::UsbCameraConfig{}), std::runtime_error);
  EXPECT_EQ(calls, (std::vector<std::string>{"stop", "release", "close", "exit"}));
}

TEST_F(UsbCameraClose, KnownDisappearanceSkipsEndpointControl)
{
  camera::UsbCamera source;
  camera::UsbCameraTestPeer::SetSession(source, true);
  camera::UsbCameraTestPeer::Disconnected(source);
  source.Close();
  EXPECT_EQ(calls, (std::vector<std::string>{"release", "close", "exit"}));
}

TEST_F(UsbCameraClose, MissingCallbacksQuarantineSessionWithoutFreeOrEndpointOperations)
{
  ASSERT_EXIT(
  {
    camera::UsbCamera source;
    camera::UsbCameraTestPeer::SetSession(source, true);
    camera::UsbCameraTestPeer::AddReceiver(source, true);
    source.Close();
    const auto report = source.CloseReport();
    if (!calls.empty() || !report.quarantined ||
    (report.receiver_stats_available && report.pending_transfers != 2) ||
    source.CloseError() != LIBUSB_ERROR_TIMEOUT)
    {std::_Exit(1);}
    source.Close();
    camera::UsbCamera another;
    try {
      another.Open(camera::UsbCameraConfig{});
    } catch (const std::exception &) {
      std::_Exit(calls.empty() ? 0 : 2);
    }
    std::_Exit(3);
  }, ::testing::ExitedWithCode(0), "");
}

TEST_F(UsbCameraClose, BlockedInitialSubmitQuarantinesWithoutReadingLockedStatistics)
{
  ASSERT_EXIT(
  {
    camera::UsbCamera source;
    camera::UsbCameraTestPeer::SetSession(source, true);
    const auto api = camera::UsbCameraTestPeer::AddReceiver(source, false, true);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
    while (!api->submit_entered.load() && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    if (!api->submit_entered.load()) {std::_Exit(1);}

    auto closed = std::async(std::launch::async, [&source]() {source.Close();});
    if (closed.wait_for(std::chrono::milliseconds(500)) != std::future_status::ready) {
      std::_Exit(2);
    }
    closed.get();
    const auto report = source.CloseReport();
    if (!calls.empty() || !report.quarantined || report.receiver_stats_available ||
    source.CloseError() != LIBUSB_ERROR_TIMEOUT)
    {std::_Exit(3);}
    source.Close();
    std::_Exit(calls.empty() ? 0 : 4);
  }, ::testing::ExitedWithCode(0), "");
}

TEST_F(UsbCameraClose, ReleaseFailureRemainsVisibleAfterRepeatedClose)
{
  camera::UsbCamera source;
  camera::UsbCameraTestPeer::SetSession(source, true);
  release_result = LIBUSB_ERROR_BUSY;
  source.Close(); source.Close();
  EXPECT_EQ(source.CloseError(), LIBUSB_ERROR_BUSY);
  EXPECT_EQ(calls.size(), 4U);
}
