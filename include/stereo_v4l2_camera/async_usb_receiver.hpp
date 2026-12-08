// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
#ifndef STEREO_V4L2_CAMERA__ASYNC_USB_RECEIVER_HPP_
#define STEREO_V4L2_CAMERA__ASYNC_USB_RECEIVER_HPP_

#include <libusb-1.0/libusb.h>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace stereo_v4l2_camera
{
// Injectable event transport: pure tests never enumerate or open USB hardware.
class UsbTransferApi
{
public:
  virtual ~UsbTransferApi() = default;
  virtual int Submit(libusb_transfer * transfer) noexcept;
  virtual int Cancel(libusb_transfer * transfer) noexcept;
  virtual int HandleEvents(libusb_context * context) noexcept;
};

struct UsbReceiveStats
{
  uint64_t payloads{0};
  uint64_t bytes{0};
  uint64_t idle_timeouts{0};
  uint64_t errors{0};
  uint64_t queue_overflows{0};
  std::size_t payload_buffer_size{0};
  std::size_t queue_size{0};
  std::size_t queue_high_water{0};
  int cancel_error{0};
  std::size_t pending_transfers{0};
  bool device_disconnected{false};
  // Steady-clock observations within this receiver, not kernel completion times.
  uint64_t event_loop_gap_max_us{0};
  uint64_t callback_lock_wait_max_us{0};
  uint64_t callback_to_submit_max_us{0};
  uint64_t submit_call_max_us{0};
  uint64_t consumer_queue_wait_max_us{0};
  uint64_t out_of_order_callbacks{0};
  std::size_t pending_low_water{0};  // Callback-observed; excludes stop/cancel.
};

// One event thread keeps requests in flight independently of frame processing.
// The completed FIFO has its own lock, so a slow USB submit cannot block Read.
// ReadPayload has a single consumer. Its reference remains valid until the next
// ReadPayload or destruction. Stop can wake a blocked reader; destruction must
// follow the consumer's exit. Every submitted transfer is drained before free.
// Continuous USB requests have no per-request timer. Read's 500 ms wait does not
// cancel them; the owning stream watchdog and Stop decide when to abort.
class AsyncUsbReceiver
{
public:
  AsyncUsbReceiver(
    libusb_context * context, libusb_device_handle * handle, uint8_t endpoint,
    std::size_t payload_size, unsigned transfer_count, unsigned queue_capacity,
    std::shared_ptr<UsbTransferApi> api = {}, bool start_immediately = true);
  ~AsyncUsbReceiver();
  AsyncUsbReceiver(const AsyncUsbReceiver &) = delete;
  AsyncUsbReceiver & operator=(const AsyncUsbReceiver &) = delete;
  const std::vector<uint8_t> & ReadPayload();
  int64_t LastPayloadHostNs() const;
  UsbReceiveStats Stats() const;
  // A busy transfer/FIFO lock returns false immediately and leaves output unchanged.
  bool TryStats(UsbReceiveStats & output) const;
  void Stop();
  // Prepare buffers/transfers before COMMIT, then start receiving after COMMIT.
  void Start();
  // Starts the event thread without waiting for the initial USB submissions.
  void StartAsync();
  // A false result leaves all transfers, buffers and context owned and alive.
  // The caller must keep this receiver AND its USB session alive until drained.
  bool StopFor(std::chrono::milliseconds timeout);
  static void ValidateBounds(std::size_t size, unsigned count, unsigned capacity);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace stereo_v4l2_camera
#endif  // STEREO_V4L2_CAMERA__ASYNC_USB_RECEIVER_HPP_
