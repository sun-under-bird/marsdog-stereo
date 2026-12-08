// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
#include "stereo_v4l2_camera/usb_camera.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>

namespace stereo_v4l2_camera
{
namespace
{
// A stalled backend may still access transfer buffers/context. Keep that session
// alive until process exit instead of freeing pending transfers or resetting USB.
// Poison the process's USB backend so a new source cannot reopen it.
std::atomic<bool> session_quarantined{false};
void CheckUsb(int result, const char * operation)
{
  if (result < 0) {
    throw std::runtime_error(std::string(operation) + ": " + libusb_error_name(result));
  }
}
uint32_t ReadLe(const uint8_t * bytes, unsigned size)
{
  uint32_t result = 0;
  for (unsigned i = 0; i < size; ++i) {
    result |= uint32_t(bytes[i]) << (8 * i);
  }
  return result;
}
void WriteLe(uint8_t * bytes, uint32_t value, unsigned size)
{
  for (unsigned i = 0; i < size; ++i) {
    bytes[i] = (value >> (8 * i)) & 255;
  }
}
}  // namespace

UsbCamera::~UsbCamera() {Close();}

void UsbCamera::Trace(const char * stage, int result) const noexcept
{
  if (trace_) {
    try {
      trace_(stage, result);
    } catch (...) {
    }                                            // Diagnostics cannot interrupt cleanup.
  }
}

void UsbCamera::Close()
{
  if (handle_ == nullptr && context_ == nullptr) {return;}
  close_error_ = 0;
  close_report_ = {};
  Trace("close.begin");
  if (receiver_) {
    Trace("cancel_drain.begin");
    const bool drained = receiver_->StopFor(std::chrono::milliseconds(shutdown_timeout_ms_));
    UsbReceiveStats stats;
    if (drained) {
      stats = receiver_->Stats();
    } else {
      close_report_.receiver_stats_available = receiver_->TryStats(stats);
    }
    close_report_.cancel_error = stats.cancel_error;
    close_report_.pending_transfers = stats.pending_transfers;
    device_disconnected_ = device_disconnected_ || stats.device_disconnected;
    Trace("cancel_drain.end", drained ? stats.cancel_error : LIBUSB_ERROR_TIMEOUT);
    if (!drained) {
      close_report_.quarantined = true;
      close_error_ = LIBUSB_ERROR_TIMEOUT;
      session_quarantined.store(true);
      // Intentionally retain receiver + its handle/context. Its event thread
      // continues draining; no object it can access is freed. The OS reclaims the
      // failed session on process exit. Never issue endpoint/interface operations
      // concurrently with outstanding callbacks.
      (void)receiver_.release();
      handle_ = nullptr;
      context_ = nullptr;
      claimed_ = stream_committed_ = false;
      Trace("close.quarantined_restart_process", close_error_);
      return;
    }
    close_error_ = stats.cancel_error;
    receiver_.reset();
  }
  if (handle_ != nullptr) {
    if (claimed_) {
      // Match Linux uvc_video_stop_streaming for a bulk stream: cancelling host
      // requests alone does not notify the device that streaming has stopped.
      // This targets only the video endpoint; never reset/rebind the device.
      if (stream_committed_ && !device_disconnected_) {
        Trace("clear_halt.begin");
        close_report_.endpoint_error = libusb_clear_halt(handle_, endpoint_);
        Trace("clear_halt.end", close_report_.endpoint_error);
        if (close_error_ == 0) {close_error_ = close_report_.endpoint_error;}
      }
      Trace("release_interface.begin");
      const int released = libusb_release_interface(handle_, interface_);
      close_report_.release_error = released;
      Trace("release_interface.end", released);
      if (close_error_ == 0 && released < 0) {close_error_ = released;}
    }
    Trace("handle.close.begin");
    libusb_close(handle_);
    Trace("handle.closed");
  }
  if (context_ != nullptr) {
    Trace("context.exit.begin");
    libusb_exit(context_);
    Trace("context.exit.end");
  }
  context_ = nullptr;
  handle_ = nullptr;
  claimed_ = false;
  stream_committed_ = false;
  interface_ = -1;
  endpoint_ = 0;
  payload_size_ = 0;
  payload_.clear();
  last_payload_host_ns_ = 0;
  product_id_ = 0;
  Trace("close.end", close_error_);
}

void UsbCamera::Open(const UsbCameraConfig & config)
{
  Close();
  if (session_quarantined.load()) {
    throw std::runtime_error("USB session quarantine: exit process and manually inspect device");
  }
  CheckUsb(close_error_, "previous USB stream close failed; inspect device and recreate source");
  if (config.width <= 0 || config.height <= 0 || config.width % 2 != 0 ||
    config.fps <= 0 || config.fps > 10000000 ||
    (config.transfer_count != 0 && (config.transfer_count < 2 || config.transfer_count > 64)) ||
    config.queue_capacity < std::max(2U, config.transfer_count) || config.queue_capacity > 4096 ||
    config.shutdown_timeout_ms < 100 || config.shutdown_timeout_ms > 30000 ||
    static_cast<uint64_t>(config.width) * config.height * 2 > 32U * 1024U * 1024U)
  {
    throw std::invalid_argument("invalid or oversized USB stream configuration");
  }
  trace_ = config.trace;
  shutdown_timeout_ms_ = config.shutdown_timeout_ms;
  device_disconnected_ = false;
  close_report_ = {};
  Trace("open.begin");
  // Raw pixels alone cannot exceed the USB2 wire rate, even before overhead.
  const bool needs_usb3 = config.require_usb3 ||
    (!config.mjpeg &&
    static_cast<uint64_t>(config.width) * config.height * 2 * config.fps > 60000000ULL);
  try {
    CheckUsb(libusb_init(&context_), "libusb_init");
    libusb_device ** devices = nullptr;
    const auto count = libusb_get_device_list(context_, &devices);
    CheckUsb(static_cast<int>(count), "enumerate USB devices");
    const auto free_devices = [](libusb_device ** list) {libusb_free_device_list(list, 1);};
    std::unique_ptr<libusb_device *, decltype(free_devices)> list(devices, free_devices);
    unsigned matches = 0;
    unsigned matching_device_ids = 0;
    int open_error = 0;
    const char * open_error_stage = "open camera";
    bool rejected_speed = false;
    for (ssize_t i = 0; i < count; ++i) {
      libusb_device_descriptor descriptor{};
      CheckUsb(libusb_get_device_descriptor(devices[i], &descriptor), "USB device descriptor");
      const bool matching_product = descriptor.idProduct == config.product_id ||
        (config.allow_usb3_variant && config.vendor_id == 0x414c && config.product_id == 0x6572 &&
        descriptor.idProduct == 0x6573);
      if (descriptor.idVendor != config.vendor_id || !matching_product) {
        continue;
      }
      ++matching_device_ids;
      // Cached negotiated speed: reject before open/resume, claim or COMMIT.
      if (needs_usb3 && libusb_get_device_speed(devices[i]) < LIBUSB_SPEED_SUPER) {
        rejected_speed = true;
        continue;
      }
      libusb_device_handle * candidate = nullptr;
      Trace("handle.open.begin");
      const int opened = libusb_open(devices[i], &candidate);
      Trace("handle.open.end", opened);
      if (opened < 0) {
        open_error = opened;
        open_error_stage = "open camera handle";
        continue;
      }
      if (!config.serial.empty()) {
        std::array<unsigned char, 256> serial{};
        Trace("serial.read.begin");
        const int length = libusb_get_string_descriptor_ascii(
          candidate, descriptor.iSerialNumber, serial.data(), serial.size());
        Trace("serial.read.end", length);
        if (length < 0 ||
          std::string(reinterpret_cast<char *>(serial.data()), length) != config.serial)
        {
          if (length < 0) {
            open_error = length;
            open_error_stage = "read camera serial number";
          }
          libusb_close(candidate);
          continue;
        }
      }
      ++matches;
      if (handle_ == nullptr) {
        handle_ = candidate;
        product_id_ = descriptor.idProduct;
      } else {libusb_close(candidate);}
    }
    if (matches > 1 || (config.serial.empty() && matching_device_ids > 1)) {
      throw std::runtime_error("multiple matching cameras; configure a unique usb_serial");
    }
    if (handle_ == nullptr) {
      if (rejected_speed) {
        throw std::runtime_error(
                "USB3 required for requested stream: below SuperSpeed; no stream opened");
      }
      if (open_error != 0) {
        // IO/TIMEOUT and a failed serial request are not permission failures.
        const std::string operation = std::string(open_error_stage) +
          (open_error == LIBUSB_ERROR_ACCESS ? " (check camera-specific udev permissions)" : "");
        CheckUsb(open_error, operation.c_str());
      }
      throw std::runtime_error("configured USB camera not found");
    }
    libusb_config_descriptor * raw_descriptor = nullptr;
    CheckUsb(
      libusb_get_active_config_descriptor(libusb_get_device(handle_), &raw_descriptor),
      "active USB configuration");
    std::unique_ptr<libusb_config_descriptor, decltype(& libusb_free_config_descriptor)> descriptor(
      raw_descriptor, libusb_free_config_descriptor);
    uint8_t format_index = 0, frame_index = 0;
    int alternate_setting = 0;
    const auto interval = static_cast<uint32_t>(10000000 / config.fps);
    for (unsigned i = 0; i < descriptor->bNumInterfaces; ++i) {
      const auto & usb_interface = descriptor->interface[i];
      for (int alternate = 0; alternate < usb_interface.num_altsetting; ++alternate) {
        const auto & setting = usb_interface.altsetting[alternate];
        if (setting.bInterfaceClass != 14 || setting.bInterfaceSubClass != 2) {continue;}
        uint8_t bulk_endpoint = 0;
        for (unsigned e = 0; e < setting.bNumEndpoints; ++e) {
          const auto & endpoint = setting.endpoint[e];
          if ((endpoint.bmAttributes & 3) == LIBUSB_TRANSFER_TYPE_BULK &&
            (endpoint.bEndpointAddress & LIBUSB_ENDPOINT_IN) != 0)
          {
            bulk_endpoint = endpoint.bEndpointAddress;
          }
        }
        if (bulk_endpoint == 0) {continue;}
        uint8_t current_format = 0, current_frame_type = 0;
        for (int p = 0; p + 3 <= setting.extra_length; ) {
          const auto * item = setting.extra + p;
          const int length = item[0];
          if (length < 3 || p + length > setting.extra_length) {
            throw std::runtime_error("malformed UVC streaming descriptor");
          }
          if (item[1] == 0x24) {
            if (item[2] == 6 || item[2] == 4 || item[2] == 0x10) {
              current_format = 0;
              current_frame_type = 0;
              if (length >= 4 && config.mjpeg && item[2] == 6) {
                current_format = item[3]; current_frame_type = 7;
              } else if (length >= 21 && !config.mjpeg && item[2] == 4 &&
                std::memcmp(item + 5, "YUY2", 4) == 0)
              {
                current_format = item[3]; current_frame_type = 5;
              }
            } else if (current_format != 0 && item[2] == current_frame_type && length >= 26 &&
              ReadLe(item + 5, 2) == static_cast<unsigned>(config.width) &&
              ReadLe(item + 7, 2) == static_cast<unsigned>(config.height))
            {
              bool supported_interval = false;
              if (item[25] != 0 && length >= 26 + item[25] * 4) {
                for (unsigned n = 0; n < item[25]; ++n) {
                  if (ReadLe(item + 26 + n * 4, 4) == interval) {supported_interval = true;}
                }
              }
              if (supported_interval) {
                interface_ = setting.bInterfaceNumber;
                alternate_setting = setting.bAlternateSetting;
                endpoint_ = bulk_endpoint;
                format_index = current_format;
                frame_index = item[3];
              }
            }
          }
          p += length;
        }
      }
    }
    if (format_index == 0 || frame_index == 0 || interface_ < 0) {
      throw std::runtime_error("requested size/format/fps not advertised by a bulk UVC interface");
    }
    // U2SC132 advertises UVC 1.10. Do not guess a different control block version.
    bool uvc_110 = false;
    for (unsigned i = 0; i < descriptor->bNumInterfaces; ++i) {
      for (int a = 0; a < descriptor->interface[i].num_altsetting; ++a) {
        const auto & setting = descriptor->interface[i].altsetting[a];
        if (setting.bInterfaceClass != 14 || setting.bInterfaceSubClass != 1) {continue;}
        for (int p = 0; p + 5 <= setting.extra_length; ) {
          const auto * item = setting.extra + p;
          if (item[0] < 3 || p + item[0] > setting.extra_length) {break;}
          if (item[1] == 0x24 && item[2] == 1 && item[0] >= 5) {
            uvc_110 = ReadLe(item + 3, 2) == 0x0110;
          }
          p += item[0];
        }
      }
    }
    if (!uvc_110) {
      throw std::runtime_error("this backend requires the verified UVC 1.10 protocol");
    }
    Trace("auto_detach.begin");
    const int detach_result = libusb_set_auto_detach_kernel_driver(handle_, 1);
    Trace("auto_detach.end", detach_result);
    CheckUsb(detach_result, "enable automatic kernel reattach");
    Trace("claim_stream_interface.begin");
    const int claim_result = libusb_claim_interface(handle_, interface_);
    Trace("claim_stream_interface.end", claim_result);
    CheckUsb(claim_result, "claim camera streaming interface");
    claimed_ = true;
    Trace("set_alternate.begin");
    const int alternate_result = libusb_set_interface_alt_setting(
      handle_, interface_, alternate_setting);
    Trace("set_alternate.end", alternate_result);
    CheckUsb(alternate_result, "UVC alternate setting");
    std::array<uint8_t, 34> probe{};
    auto control = [&](bool input, uint8_t request, uint16_t selector, const char * operation) {
        const char * begin = selector == 2 ? "uvc.commit.begin" :
          (input ? "uvc.get_probe.begin" : "uvc.set_probe.begin");
        const char * end = selector == 2 ? "uvc.commit.end" :
          (input ? "uvc.get_probe.end" : "uvc.set_probe.end");
        Trace(begin);
        const int result = libusb_control_transfer(
          handle_, input ? 0xa1 : 0x21, request, selector << 8,
            static_cast<uint16_t>(interface_), probe.data(), probe.size(), 1500);
        Trace(end, result);
        const std::string detail = std::string("UVC probe/commit ") + operation;
        CheckUsb(result, detail.c_str());
        if (result != static_cast<int>(probe.size())) {
          throw std::runtime_error("short UVC probe/commit control transfer: " + detail);
        }
      };
    control(true, 0x81, 1, "GET_CUR PROBE (initial)");
    WriteLe(probe.data(), 1, 2);  // dwFrameInterval is specified.
    probe[2] = format_index;
    probe[3] = frame_index;
    WriteLe(probe.data() + 4, interval, 4);
    control(false, 1, 1, "SET_CUR PROBE");
    control(true, 0x81, 1, "GET_CUR PROBE (negotiated)");
    if (probe[2] != format_index || probe[3] != frame_index ||
      ReadLe(probe.data() + 4, 4) != interval)
    {
      throw std::runtime_error("camera rejected the requested UVC stream profile");
    }
    payload_size_ = ReadLe(probe.data() + 22, 4);
    if (payload_size_ < 512 || payload_size_ > 16U * 1024U * 1024U) {
      throw std::runtime_error("invalid negotiated maximum UVC bulk payload size");
    }
    if (config.transfer_count != 0) {
      AsyncUsbReceiver::ValidateBounds(payload_size_, config.transfer_count, config.queue_capacity);
    }
    payload_.reserve(payload_size_);
    if (config.transfer_count != 0) {
      receiver_ = std::make_unique<AsyncUsbReceiver>(
        context_, handle_, endpoint_, payload_size_, config.transfer_count, config.queue_capacity,
        std::shared_ptr<UsbTransferApi>{}, false);
    }
    control(false, 1, 2, "SET_CUR COMMIT");  // Payload/transfer buffers already allocated.
    stream_committed_ = true;
    // The capture watchdog must run even when the first libusb submit stalls.
    if (receiver_) {receiver_->StartAsync();}
    Trace("open.end");
  } catch (...) {
    Close();
    throw;
  }
}

const std::vector<uint8_t> & UsbCamera::ReadPayload()
{
  if (handle_ == nullptr) {throw std::runtime_error("camera is not open");}
  if (receiver_) {return receiver_->ReadPayload();}
  payload_.resize(payload_size_);
  int transferred = 0;
  const int result = libusb_bulk_transfer(
    handle_, endpoint_, payload_.data(), static_cast<int>(payload_.size()), &transferred, 500);
  if (result == LIBUSB_ERROR_NO_DEVICE) {device_disconnected_ = true;}
  if (result == LIBUSB_ERROR_TIMEOUT && transferred == 0) {
    payload_.clear();
    return payload_;
  }
  CheckUsb(result, "camera bulk read (partial transfers are discarded on reconnect)");
  last_payload_host_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
  if (transferred <= 0) {payload_.clear();} else {payload_.resize(transferred);}
  return payload_;
}

int64_t UsbCamera::LastPayloadHostNs() const
{
  return receiver_ ? receiver_->LastPayloadHostNs() : last_payload_host_ns_;
}

UsbReceiveStats UsbCamera::ReceiveStats() const
{
  return receiver_ ? receiver_->Stats() : UsbReceiveStats{};
}

bool UsbCamera::TryReceiveStats(UsbReceiveStats & output) const
{
  if (receiver_) {return receiver_->TryStats(output);}
  output = {};
  return true;
}
}  // namespace stereo_v4l2_camera
