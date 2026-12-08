// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
// Standalone audit harness. All device I/O is replaced by linker wrappers.
// Compile against the actual usb_camera.cpp and async_usb_receiver.cpp.
#include "stereo_v4l2_camera/usb_camera.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cstring>
#include <deque>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace
{
uint16_t product = 0x6573;
int fail_control = 0, control_calls = 0, halt_result = 0;
int open_result = 0, serial_result = 8, claim_result = 0;
bool short_control = false, fail_alloc = false;
std::vector<std::string> trace;
std::array<unsigned char, 34> negotiated{};
std::array<unsigned char, 5> vc_extra{5, 0x24, 1, 0x10, 1};
std::array<unsigned char, 57> vs_extra{};
libusb_endpoint_descriptor endpoint{};
std::array<libusb_interface_descriptor, 2> settings{};
std::array<libusb_interface, 2> interfaces{};
libusb_config_descriptor configuration{};
libusb_device * device = reinterpret_cast<libusb_device *>(uintptr_t{1});
libusb_device_handle * handle = reinterpret_cast<libusb_device_handle *>(uintptr_t{2});
libusb_context * context = reinterpret_cast<libusb_context *>(uintptr_t{3});
std::array<libusb_device *, 2> devices{device, nullptr};
std::mutex cancelled_mutex;
std::deque<libusb_transfer *> cancelled;
void Require(bool value, const char * reason)
{
  if (!value) {throw std::runtime_error(reason);}
}
void Le(unsigned char * data, uint32_t value, unsigned count)
{
  for (unsigned i = 0; i < count; ++i) {
    data[i] = (value >> (8 * i)) & 255;
  }
}
void Reset()
{
  trace.clear(); control_calls = 0; fail_control = 0; halt_result = 0; short_control = false;
  fail_alloc = false;
  open_result = 0; serial_result = 8; claim_result = 0;
  negotiated.fill(0);
  negotiated[2] = negotiated[3] = 1;
  Le(negotiated.data() + 4, 666666, 4);
  Le(negotiated.data() + 18, 1280 * 480 * 2, 4);
  Le(negotiated.data() + 22, 32768, 4);
  vs_extra.fill(0);
  vs_extra[0] = 27; vs_extra[1] = 0x24; vs_extra[2] = 4; vs_extra[3] = 1;
  std::memcpy(vs_extra.data() + 5, "YUY2", 4);
  auto * frame = vs_extra.data() + 27;
  frame[0] = 30; frame[1] = 0x24; frame[2] = 5; frame[3] = 1;
  Le(frame + 5, 1280, 2); Le(frame + 7, 480, 2);
  frame[25] = 1; Le(frame + 26, 666666, 4);
  endpoint = {}; endpoint.bEndpointAddress = 0x83; endpoint.bmAttributes = 2;
  settings = {};
  settings[0].bInterfaceClass = 14; settings[0].bInterfaceSubClass = 1;
  settings[0].extra = vc_extra.data(); settings[0].extra_length = vc_extra.size();
  settings[1].bInterfaceNumber = 1; settings[1].bInterfaceClass = 14;
  settings[1].bInterfaceSubClass = 2; settings[1].bNumEndpoints = 1;
  settings[1].endpoint = &endpoint;
  settings[1].extra = vs_extra.data(); settings[1].extra_length = vs_extra.size();
  for (unsigned i = 0; i < 2; ++i) {
    interfaces[i] = {&settings[i], 1};
  }
  configuration = {}; configuration.bNumInterfaces = 2;
  configuration.interface = interfaces.data();
}
bool Contains(const std::string & name)
{
  for (const auto & entry : trace) {
    if (entry == name) {
      return true;
    }
  }
  return false;
}
}

extern "C" {
int __wrap_libusb_init(libusb_context ** out) {trace.push_back("init"); *out = context; return 0;}
void __wrap_libusb_exit(libusb_context *) {trace.push_back("exit");}
ssize_t __wrap_libusb_get_device_list(libusb_context *, libusb_device *** out)
{
  trace.push_back("enumerate"); *out = devices.data(); return 1;
}
void __wrap_libusb_free_device_list(libusb_device **, int) {}
int __wrap_libusb_get_device_descriptor(libusb_device *, libusb_device_descriptor * out)
{
  *out = {}; out->idVendor = 0x414c; out->idProduct = product; out->iSerialNumber = 3;
  return 0;
}
int __wrap_libusb_open(libusb_device *, libusb_device_handle ** out)
{
  trace.push_back("open");
  if (open_result < 0) {return open_result;}
  *out = handle;
  return 0;
}
void __wrap_libusb_close(libusb_device_handle *) {trace.push_back("close");}
int __wrap_libusb_get_string_descriptor_ascii(
  libusb_device_handle *, uint8_t index,
  unsigned char * data, int size)
{
  Require(index == 3 && size >= 8, "unexpected serial request");
  trace.push_back("read_serial");
  if (serial_result < 0) {return serial_result;}
  std::memcpy(data, "00.00.01", 8);
  return 8;
}
libusb_device * __wrap_libusb_get_device(libusb_device_handle *) {return device;}
int __wrap_libusb_get_device_speed(libusb_device *)
{
  return product == 0x6572 ? LIBUSB_SPEED_HIGH : LIBUSB_SPEED_SUPER;
}
int __wrap_libusb_get_active_config_descriptor(
  libusb_device *,
  libusb_config_descriptor ** out) {*out = &configuration; return 0;}
void __wrap_libusb_free_config_descriptor(libusb_config_descriptor *) {}
int __wrap_libusb_set_auto_detach_kernel_driver(libusb_device_handle *, int enabled)
{
  Require(enabled == 1, "unexpected auto detach"); trace.push_back("auto_detach"); return 0;
}
int __wrap_libusb_claim_interface(libusb_device_handle *, int number)
{
  Require(number == 1, "control interface claimed");
  trace.push_back("claim_vs_1"); return claim_result;
}
int __wrap_libusb_set_interface_alt_setting(libusb_device_handle *, int number, int alternate)
{
  Require(number == 1 && alternate == 0, "unexpected interface setting");
  trace.push_back("set_vs_alt_0"); return 0;
}
int __wrap_libusb_control_transfer(
  libusb_device_handle *, uint8_t type, uint8_t request,
  uint16_t value, uint16_t index, unsigned char * data, uint16_t length, unsigned int timeout)
{
  Require(
    (type == 0xa1 || type == 0x21) && index == 1 && length == 34 && timeout == 1500,
    "unexpected USB control recipient/type/size/timeout");
  Require(value == 0x0100 || value == 0x0200, "non-probe/commit selector");
  Require(
    (type == 0xa1 && request == 0x81 && value == 0x0100) ||
    (type == 0x21 && request == 1), "unexpected control operation");
  const std::string action = (type == 0xa1 ? "get_probe" :
    (value == 0x0100 ? "set_probe" : "set_commit"));
  trace.push_back(action); ++control_calls;
  if (control_calls == fail_control) {return LIBUSB_ERROR_TIMEOUT;}
  if (short_control) {return length - 1;}
  if (type == 0xa1) {std::memcpy(data, negotiated.data(), length);} else {
    Require(data[2] == 1 && data[3] == 1, "wrong format/frame");
    if (value == 0x0100) {std::memcpy(negotiated.data(), data, length);}
  }
  return length;
}
int __wrap_libusb_clear_halt(libusb_device_handle *, unsigned char ep)
{
  Require(ep == 0x83, "wrong halt endpoint"); trace.push_back("clear_halt_83"); return halt_result;
}
int __wrap_libusb_release_interface(libusb_device_handle *, int number)
{
  Require(number == 1, "control interface released"); trace.push_back("release_vs_1"); return 0;
}
int __wrap_libusb_bulk_transfer(
  libusb_device_handle *, unsigned char, unsigned char *,
  int, int *, unsigned int) {throw std::runtime_error("unexpected real bulk read in audit");}
libusb_transfer * __real_libusb_alloc_transfer(int);
libusb_transfer * __wrap_libusb_alloc_transfer(int count)
{
  return fail_alloc ? nullptr : __real_libusb_alloc_transfer(count);
}
int __wrap_libusb_submit_transfer(libusb_transfer * transfer)
{
  Require(Contains("set_commit"), "request submitted before COMMIT");
  Require(
    transfer->endpoint == 0x83 && transfer->timeout == 0,
    "async endpoint/timeout changed"); return 0;
}
int __wrap_libusb_cancel_transfer(libusb_transfer * transfer)
{
  std::lock_guard<std::mutex> lock(cancelled_mutex); cancelled.push_back(transfer); return 0;
}
int __wrap_libusb_handle_events_timeout_completed(libusb_context *, timeval *, int *)
{
  libusb_transfer * transfer = nullptr;
  {
    std::lock_guard<std::mutex> lock(cancelled_mutex);
    if (!cancelled.empty()) {transfer = cancelled.front(); cancelled.pop_front();}
  }
  if (transfer) {
    transfer->status = LIBUSB_TRANSFER_CANCELLED; transfer->actual_length = 0;
    transfer->callback(transfer);
  } else {std::this_thread::sleep_for(std::chrono::milliseconds(1));}
  return 0;
}
int __wrap_libusb_reset_device(libusb_device_handle *)
{
  throw std::runtime_error("forbidden reset_device");
}
int __wrap_libusb_set_configuration(libusb_device_handle *, int)
{
  throw std::runtime_error("forbidden set_configuration");
}
int __wrap_libusb_detach_kernel_driver(libusb_device_handle *, int)
{
  throw std::runtime_error("unexpected explicit detach");
}
int __wrap_libusb_attach_kernel_driver(libusb_device_handle *, int)
{
  throw std::runtime_error("unexpected explicit attach");
}
}


class UsbCameraProtocol : public ::testing::TestWithParam<int> {};

TEST_P(UsbCameraProtocol, PreflightNegotiationAndFailureCleanupNeverUseVendorOrPortReset)
{
  const int scenario = GetParam();
  Reset();
  product = (scenario == 1 || scenario == 7 || scenario == 13) ? 0x6572 : 0x6573;
  stereo_v4l2_camera::UsbCameraConfig config;
  config.width = 1280; config.height = 480; config.fps = 15; config.mjpeg = false;
  config.serial = "00.00.01"; config.transfer_count = scenario == 2 ? 16 : 0;
  if (scenario == 3) {config.width = 2560;}
  if (scenario == 4) {fail_control = 2;}
  if (scenario == 5) {fail_control = 4;}
  if (scenario == 6) {halt_result = LIBUSB_ERROR_IO;}
  if (scenario == 7) {config.require_usb3 = true;}
  if (scenario == 8) {
    config.transfer_count = 16; config.queue_capacity = 1024;
    Le(negotiated.data() + 22, 65536, 4);
  }
  if (scenario == 9) {short_control = true;}
  if (scenario == 10) {config.trace = [](const auto &, int) {throw std::runtime_error("logger");};}
  if (scenario == 11) {config.shutdown_timeout_ms = 0;}
  if (scenario == 12) {config.transfer_count = 16; fail_alloc = true;}
  if (scenario == 13) {config.width = 2560; config.height = 960; config.fps = 30;}
  stereo_v4l2_camera::UsbCamera source;
  bool failed = false;
  try {
    source.Open(config);
  } catch (const std::exception &) {
    failed = true;
  }
  EXPECT_EQ(
    failed,
    (scenario >= 3 && scenario <= 5) || (scenario >= 7 && scenario <= 9) || scenario == 11 ||
    scenario == 12 || scenario == 13);
  source.Close(); const auto first_close_trace = trace; source.Close();
  EXPECT_EQ(trace, first_close_trace);
  if (scenario <= 2 || scenario == 6 || scenario == 10) {
    EXPECT_EQ(control_calls, 4);
    EXPECT_TRUE(Contains("set_commit")); EXPECT_TRUE(Contains("clear_halt_83"));
  } else if (scenario == 3 || scenario == 7 || scenario == 11 || scenario == 13) {
    EXPECT_EQ(control_calls, 0); EXPECT_FALSE(Contains("claim_vs_1"));
    if (scenario == 7 || scenario == 13) {EXPECT_FALSE(Contains("open"));}
    if (scenario == 11) {EXPECT_TRUE(trace.empty());}
  } else {
    EXPECT_FALSE(Contains("clear_halt_83")); EXPECT_TRUE(Contains("release_vs_1"));
    if (scenario == 8 || scenario == 12) {EXPECT_FALSE(Contains("set_commit"));}
  }
  if (scenario == 6) {
    EXPECT_EQ(source.CloseError(), LIBUSB_ERROR_IO);
    const auto old = trace;
    EXPECT_THROW(source.Open(config), std::runtime_error);
    EXPECT_EQ(trace, old);
  }
}

INSTANTIATE_TEST_SUITE_P(UsbLifecycle, UsbCameraProtocol, ::testing::Range(0, 14));

TEST(UsbRestart, FailedProbeReportsOperationAndReleasesBeforeNextOpen)
{
  for (int failure = 1; failure <= 4; ++failure) {
    SCOPED_TRACE(failure);
    Reset();
    product = 0x6573;
    fail_control = failure;
    stereo_v4l2_camera::UsbCameraConfig config;
    config.width = 1280; config.height = 480; config.fps = 15; config.mjpeg = false;
    config.serial = "00.00.01"; config.transfer_count = 0;
    stereo_v4l2_camera::UsbCamera source;
    try {
      source.Open(config);
      FAIL() << "injected control timeout did not fail Open";
    } catch (const std::runtime_error & error) {
      const std::string message = error.what();
      const char * operation = failure == 4 ? "SET_CUR COMMIT" :
        (failure == 2 ? "SET_CUR PROBE" :
        (failure == 1 ? "GET_CUR PROBE (initial)" : "GET_CUR PROBE (negotiated)"));
      EXPECT_NE(message.find(operation), std::string::npos);
      EXPECT_NE(message.find("LIBUSB_ERROR_TIMEOUT"), std::string::npos);
    }
    ASSERT_GE(trace.size(), 3U);
    EXPECT_EQ(
      std::vector<std::string>(trace.end() - 3, trace.end()),
      (std::vector<std::string>{"release_vs_1", "close", "exit"}));
    EXPECT_EQ(source.CloseError(), 0);
    EXPECT_FALSE(source.CloseReport().quarantined);
    Reset();  // Only fake device state is restored; reuse the real UsbCamera.
    config.transfer_count = 16;
    ASSERT_NO_THROW(source.Open(config));
    source.Close();
    EXPECT_EQ(source.CloseError(), 0);
    EXPECT_EQ(source.CloseReport().pending_transfers, 0U);
    EXPECT_TRUE(Contains("clear_halt_83"));
  }
}

TEST(UsbRestart, HandleAndSerialErrorsKeepDistinctStagesAndPermissionHints)
{
  for (int failure = 0; failure < 3; ++failure) {
    SCOPED_TRACE(failure);
    Reset();
    product = 0x6573;
    if (failure == 0) {open_result = LIBUSB_ERROR_IO;}
    if (failure == 1) {open_result = LIBUSB_ERROR_ACCESS;}
    if (failure == 2) {serial_result = LIBUSB_ERROR_TIMEOUT;}
    stereo_v4l2_camera::UsbCameraConfig config;
    config.width = 1280; config.height = 480; config.fps = 15; config.mjpeg = false;
    config.serial = "00.00.01"; config.transfer_count = 0;
    stereo_v4l2_camera::UsbCamera source;
    try {
      source.Open(config);
      FAIL() << "injected open/serial error did not fail Open";
    } catch (const std::runtime_error & error) {
      const std::string message = error.what();
      EXPECT_NE(
        message.find(failure == 2 ? "read camera serial number" : "open camera handle"),
        std::string::npos);
      EXPECT_EQ(message.find("udev permissions") != std::string::npos, failure == 1);
    }
    EXPECT_FALSE(Contains("claim_vs_1"));
    EXPECT_EQ(Contains("close"), failure == 2);
    EXPECT_EQ(trace.back(), "exit");
    Reset();
    ASSERT_NO_THROW(source.Open(config));
    source.Close();
    EXPECT_EQ(source.CloseError(), 0);
  }
}

TEST(UsbRestart, ClaimFailureTracesResultAndDoesNotReleaseUnclaimedInterface)
{
  Reset();
  product = 0x6573;
  claim_result = LIBUSB_ERROR_BUSY;
  std::vector<std::pair<std::string, int>> phases;
  stereo_v4l2_camera::UsbCameraConfig config;
  config.width = 1280; config.height = 480; config.fps = 15; config.mjpeg = false;
  config.serial = "00.00.01"; config.transfer_count = 0;
  config.trace = [&](const auto & phase, int result) {phases.emplace_back(phase, result);};
  stereo_v4l2_camera::UsbCamera source;
  EXPECT_THROW(source.Open(config), std::runtime_error);
  EXPECT_NE(
    std::find(
      phases.begin(), phases.end(),
      std::make_pair(std::string("claim_stream_interface.end"), int(LIBUSB_ERROR_BUSY))),
    phases.end());
  EXPECT_FALSE(Contains("release_vs_1"));
  EXPECT_FALSE(Contains("set_commit"));
  EXPECT_EQ(
    std::vector<std::string>(trace.end() - 2, trace.end()),
    (std::vector<std::string>{"close", "exit"}));
  Reset();
  ASSERT_NO_THROW(source.Open(config));
  source.Close();
  EXPECT_EQ(source.CloseError(), 0);
}
