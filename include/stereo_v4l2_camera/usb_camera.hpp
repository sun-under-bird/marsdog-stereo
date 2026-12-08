// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
#ifndef STEREO_V4L2_CAMERA__USB_CAMERA_HPP_
#define STEREO_V4L2_CAMERA__USB_CAMERA_HPP_

#include <libusb-1.0/libusb.h>
#include "stereo_v4l2_camera/async_usb_receiver.hpp"
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace stereo_v4l2_camera
{
struct UsbCameraConfig
{
  uint16_t vendor_id{0x414c};
  uint16_t product_id{0x6572};
  std::string serial;
  int width{2560};
  int height{960};
  int fps{30};
  bool mjpeg{true};
  bool allow_usb3_variant{true};
  unsigned transfer_count{16};  // 0 selects the retained synchronous comparison path.
  unsigned queue_capacity{256};
  bool require_usb3{false};
  int shutdown_timeout_ms{3000};
  std::function<void(const std::string &, int)> trace;
};

struct UsbCloseReport
{
  int cancel_error{0};
  int endpoint_error{0};
  int release_error{0};
  std::size_t pending_transfers{0};
  bool quarantined{false};
  bool receiver_stats_available{true};
};

// Owns only the selected camera's streaming interface. Kernel reattachment is
// requested on Close; see U2SC132.md for camera-specific recovery limitations.
class UsbCaptureSource
{
public:
  virtual ~UsbCaptureSource() = default;
  virtual void Open(const UsbCameraConfig & config) = 0;
  virtual void Close() = 0;
  virtual const std::vector<uint8_t> & ReadPayload() = 0;
  virtual int64_t LastPayloadHostNs() const {return 0;}
  virtual UsbReceiveStats ReceiveStats() const {return {};}
  // Native USB skips a busy statistics snapshot instead of delaying capture.
  // Other injected sources retain their existing statistics behavior.
  virtual bool TryReceiveStats(UsbReceiveStats & output) const
  {
    output = ReceiveStats();
    return true;
  }
  virtual uint16_t ProductId() const {return 0;}
  virtual int CloseError() const {return 0;}
  virtual UsbCloseReport CloseReport() const {return {};}
};

class UsbCamera : public UsbCaptureSource
{
public:
  UsbCamera() = default;
  ~UsbCamera() override;
  UsbCamera(const UsbCamera &) = delete;
  UsbCamera & operator=(const UsbCamera &) = delete;
  void Open(const UsbCameraConfig & config) override;
  void Close() override;
  // Returns one complete UVC bulk payload, or an empty vector on an idle timeout.
  // The reference lasts until the next ReadPayload or Close. One consumer only.
  // A timeout after partial delivery is an error requiring a fresh capture session.
  const std::vector<uint8_t> & ReadPayload() override;
  int64_t LastPayloadHostNs() const override;
  UsbReceiveStats ReceiveStats() const override;
  bool TryReceiveStats(UsbReceiveStats & output) const override;
  uint16_t ProductId() const override {return product_id_;}
  // First stop/release failure, retained across repeated Close calls. A failed
  // close requires a new capture source after manual device inspection.
  int CloseError() const override {return close_error_;}
  UsbCloseReport CloseReport() const override {return close_report_;}

private:
  friend struct UsbCameraTestPeer;
  libusb_context * context_{nullptr};
  libusb_device_handle * handle_{nullptr};
  int interface_{-1};
  bool claimed_{false};
  bool stream_committed_{false};
  int close_error_{0};
  UsbCloseReport close_report_;
  int shutdown_timeout_ms_{3000};
  bool device_disconnected_{false};
  std::function<void(const std::string &, int)> trace_;
  void Trace(const char * stage, int result = 0) const noexcept;
  uint8_t endpoint_{0};
  std::size_t payload_size_{0};
  std::vector<uint8_t> payload_;
  std::unique_ptr<AsyncUsbReceiver> receiver_;
  int64_t last_payload_host_ns_{0};
  uint16_t product_id_{0};
};
}  // namespace stereo_v4l2_camera
#endif  // STEREO_V4L2_CAMERA__USB_CAMERA_HPP_
