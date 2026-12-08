// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
#include "stereo_v4l2_camera/async_usb_receiver.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>

namespace stereo_v4l2_camera
{
int UsbTransferApi::Submit(libusb_transfer * transfer) noexcept
{
  return libusb_submit_transfer(transfer);
}
int UsbTransferApi::Cancel(libusb_transfer * transfer) noexcept
{
  return libusb_cancel_transfer(transfer);
}
int UsbTransferApi::HandleEvents(libusb_context * context) noexcept
{
  timeval timeout{0, 10000};
  return libusb_handle_events_timeout_completed(context, &timeout, nullptr);
}

struct AsyncUsbReceiver::Impl
{
  using Clock = std::chrono::steady_clock;
  static uint64_t Microseconds(Clock::time_point since, Clock::time_point now = Clock::now())
  {
    return static_cast<uint64_t>(
      std::chrono::duration_cast<std::chrono::microseconds>(now - since).count());
  }

  struct Slot
  {
    Impl * owner{nullptr};
    libusb_transfer * transfer{nullptr};
    std::vector<uint8_t> buffer;
    uint64_t sequence{0};
    int64_t host_ns{0};
    bool pending{false};
    bool completed{false};
    Clock::time_point completed_at{};
  };
  struct Completed
  {
    std::vector<uint8_t> buffer;
    int64_t host_ns{0};
    Clock::time_point completed_at{};
  };

  Impl(
    libusb_context * context_value, libusb_device_handle * handle_value,
    uint8_t endpoint_value, std::size_t size, unsigned count, unsigned capacity,
    std::shared_ptr<UsbTransferApi> api_value, bool start_immediately)
  : context(context_value), handle(handle_value), endpoint(endpoint_value), payload_size(size),
    api(api_value ? std::move(api_value) : std::make_shared<UsbTransferApi>())
  {
    AsyncUsbReceiver::ValidateBounds(size, count, capacity);
    stats.pending_low_water = count;
    stats.payload_buffer_size = size;
    slots.resize(count);
    ready.resize(capacity);
    payload.resize(size);
    try {
      for (auto & entry : ready) {entry.buffer.resize(size);}
      for (auto & slot : slots) {
        slot.owner = this;
        slot.buffer.resize(size);
        slot.transfer = libusb_alloc_transfer(0);
        if (!slot.transfer) {throw std::bad_alloc();}
      }
      if (start_immediately) {Start(true);}
    } catch (...) {
      Stop();
      Free();
      throw;
    }
  }

  ~Impl() {Stop(); Free();}

  void Start(bool wait_for_initial_submissions)
  {
    std::unique_lock<std::mutex> lock(queue_mutex);
    if (started || stopping || events.joinable()) {
      throw std::logic_error("USB receiver cannot be started twice");
    }
    events = std::thread(&Impl::Run, this);
    if (wait_for_initial_submissions) {
      state_changed.wait(lock, [this]() {return started;});
    }
    // Read reports submit failures after the session owner has the receiver.
  }

  void Free()
  {
    for (auto & slot : slots) {
      if (slot.transfer) {libusb_free_transfer(slot.transfer); slot.transfer = nullptr;}
    }
  }

  // Failure is written with both locks held. Readers may use either lock;
  // all paths taking both acquire the transfer lock first.
  void FailWithQueueLock(const char * reason)
  {
    if (!failure) {failure = reason; ++stats.errors;}
    payload_ready.notify_all();
  }

  void Fail(const char * reason)
  {
    std::lock_guard<std::mutex> lock(queue_mutex);
    FailWithQueueLock(reason);
  }

  bool Submit(Slot & slot)
  {
    if (stopping) {return false;}
    slot.buffer.resize(payload_size);
    libusb_fill_bulk_transfer(
      slot.transfer, handle, endpoint, slot.buffer.data(), static_cast<int>(payload_size),
      &Impl::Callback, &slot, 0);
    // Continuous requests stay pending through startup/idle. A per-transfer
    // timer cancels the whole in-flight batch on every idle interval and can race
    // the controller's completion events. Read's bounded wait and the caller's
    // stream watchdog detect missing data; Stop explicitly cancels and drains.
    slot.sequence = submitted++;
    slot.completed = false;
    const auto started = Clock::now();
    if (slot.completed_at != Clock::time_point{}) {
      stats.callback_to_submit_max_us = std::max(
        stats.callback_to_submit_max_us, Microseconds(slot.completed_at, started));
    }
    const int result = api->Submit(slot.transfer);
    stats.submit_call_max_us = std::max(stats.submit_call_max_us, Microseconds(started));
    slot.completed_at = {};
    if (result < 0) {Fail("asynchronous USB submit failed"); return false;}
    slot.pending = true;
    ++pending;
    return true;
  }

  static void LIBUSB_CALL Callback(libusb_transfer * transfer)
  {
    const auto arrived = Clock::now();
    auto & slot = *static_cast<Slot *>(transfer->user_data);
    auto & self = *slot.owner;
    std::lock_guard<std::mutex> lock(self.mutex);
    const auto locked = Clock::now();
    slot.pending = false;
    slot.completed = true;
    if (transfer->status == LIBUSB_TRANSFER_NO_DEVICE) {self.stats.device_disconnected = true;}
    slot.host_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
    --self.pending;
    if (self.stopping || self.failure) {return;}
    slot.completed_at = arrived;
    self.stats.callback_lock_wait_max_us = std::max(
      self.stats.callback_lock_wait_max_us, Microseconds(arrived, locked));
    self.stats.pending_low_water = std::min(self.stats.pending_low_water, self.pending);
    if (slot.sequence != self.consumed) {++self.stats.out_of_order_callbacks;}
    // Completion callbacks need not arrive in submission order. The UVC stream
    // is fed in request order, with buffers retained until their turn arrives.
    while (true) {
      Slot * next = nullptr;
      for (auto & candidate : self.slots) {
        if (candidate.completed && candidate.sequence == self.consumed) {next = &candidate; break;}
      }
      if (!next) {break;}
      auto * current = next->transfer;
      ++self.consumed;
      if (current->status == LIBUSB_TRANSFER_TIMED_OUT && current->actual_length == 0) {
        ++self.stats.idle_timeouts;
        self.Fail("unexpected asynchronous USB timeout; restart stream after device inspection");
        return;
      } else if (current->status != LIBUSB_TRANSFER_COMPLETED || current->actual_length < 0 ||
        static_cast<std::size_t>(current->actual_length) > self.payload_size)
      {
        self.Fail("asynchronous USB transfer failed/partial timeout; restart stream");
        return;
      } else if (current->actual_length > 0) {
        next->buffer.resize(current->actual_length);
        {
          std::lock_guard<std::mutex> queue_lock(self.queue_mutex);
          if (self.ready_count == self.ready.size()) {
            ++self.stats.queue_overflows;
            self.FailWithQueueLock(
              "USB completion queue overflow; no payloads overwritten; restart stream");
            return;
          }
          auto & destination = self.ready[self.tail];
          destination.buffer.swap(next->buffer);
          destination.host_ns = next->host_ns;
          destination.completed_at = next->completed_at;
          self.tail = (self.tail + 1) % self.ready.size();
          ++self.ready_count;
          ++self.stats.payloads;
          self.stats.bytes += current->actual_length;
          if (self.ready_count > self.stats.queue_high_water) {
            self.stats.queue_high_water = self.ready_count;
          }
        }
        // Release the FIFO lock before supplementing USB requests. The consumer
        // can take this payload while Submit retains the transfer-state lock.
        self.payload_ready.notify_one();
      }
      if (!self.Submit(*next)) {return;}
    }
  }

  void Run()
  {
    {
      std::lock_guard<std::mutex> lock(mutex);
      for (auto & slot : slots) {if (!Submit(slot)) {break;}}
    }
    {
      std::lock_guard<std::mutex> lock(queue_mutex);
      started = true;
      state_changed.notify_all();
    }
    bool cancelling = false;
    Clock::time_point previous_events{};
    while (true) {
      std::array<libusb_transfer *, 64> cancellations{};
      unsigned cancel_count = 0;
      {
        std::lock_guard<std::mutex> lock(mutex);
        if ((stopping || failure) && !cancelling) {
          cancelling = true;
          for (auto & slot : slots) {
            if (slot.pending) {cancellations[cancel_count++] = slot.transfer;}
          }
        }
        if (cancelling && pending == 0) {break;}
      }
      // Keep cancellation I/O outside the transfer lock so stats remain available.
      for (unsigned i = 0; i < cancel_count; ++i) {
        const int result = api->Cancel(cancellations[i]);
        std::lock_guard<std::mutex> lock(mutex);
        // NOT_FOUND can race with a completion already queued by libusb.
        if (result < 0 && result != LIBUSB_ERROR_NOT_FOUND && stats.cancel_error == 0) {
          stats.cancel_error = result;
        }
        if (result == LIBUSB_ERROR_NO_DEVICE) {stats.device_disconnected = true;}
      }
      const auto event_start = Clock::now();
      if (previous_events != Clock::time_point{}) {
        std::lock_guard<std::mutex> lock(mutex);
        stats.event_loop_gap_max_us = std::max(
          stats.event_loop_gap_max_us, Microseconds(previous_events, event_start));
      }
      previous_events = event_start;
      const int result = api->HandleEvents(context);
      if (result < 0 && result != LIBUSB_ERROR_INTERRUPTED) {
        {
          std::lock_guard<std::mutex> lock(mutex);
          Fail("USB event processing failed; restart stream");
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
    }
    std::lock_guard<std::mutex> lock(queue_mutex);
    stopped = true;
    state_changed.notify_all();
    payload_ready.notify_all();
  }

  // The queue lock is never held across USB I/O. It pairs the stop request
  // with Read's wakeup and protects the event thread's lifecycle.
  void RequestStop()
  {
    stopping = true;
    payload_ready.notify_all();
  }

  void Stop()
  {
    std::unique_lock<std::mutex> lock(queue_mutex);
    RequestStop();
    if (events.joinable()) {
      state_changed.wait(lock, [this]() {return stopped;});
      // Run releases the queue lock for the last time before this join.
      if (events.joinable()) {events.join();}
    }
  }

  bool StopFor(std::chrono::milliseconds timeout)
  {
    std::unique_lock<std::mutex> lock(queue_mutex);
    RequestStop();
    if (events.joinable() && !state_changed.wait_for(lock, timeout, [this]() {return stopped;})) {
      return false;
    }
    if (events.joinable()) {events.join();}
    return true;
  }

  const std::vector<uint8_t> & Read()
  {
    std::unique_lock<std::mutex> lock(queue_mutex);
    payload_ready.wait_for(
      lock, std::chrono::milliseconds(500), [this]() {
        return failure || stopping || stopped || ready_count != 0;
      });
    if (failure) {throw std::runtime_error(failure);}
    if (stopping || stopped) {throw std::runtime_error("USB receiver stopped");}
    if (ready_count == 0) {payload.clear(); last_host_ns = 0; return payload;}
    auto & entry = ready[head];
    stats.consumer_queue_wait_max_us = std::max(
      stats.consumer_queue_wait_max_us, Microseconds(entry.completed_at));
    payload.swap(entry.buffer);
    last_host_ns = entry.host_ns;
    head = (head + 1) % ready.size();
    --ready_count;
    return payload;
  }

  libusb_context * context;
  libusb_device_handle * handle;
  uint8_t endpoint;
  std::size_t payload_size;
  std::shared_ptr<UsbTransferApi> api;
  std::vector<Slot> slots;
  std::vector<Completed> ready;
  std::vector<uint8_t> payload;
  std::thread events;
  // USB transfer state, Submit and cancellation accounting retain their lock.
  mutable std::mutex mutex;
  mutable std::mutex queue_mutex;
  std::condition_variable state_changed;
  std::condition_variable payload_ready;
  UsbReceiveStats stats;
  std::size_t head{0}, tail{0}, ready_count{0}, pending{0};
  uint64_t submitted{0}, consumed{0};
  int64_t last_host_ns{0};
  const char * failure{nullptr};
  std::atomic<bool> stopping{false};
  bool started{false}, stopped{false};
};

AsyncUsbReceiver::AsyncUsbReceiver(
  libusb_context * context, libusb_device_handle * handle, uint8_t endpoint,
  std::size_t payload_size, unsigned transfer_count, unsigned queue_capacity,
  std::shared_ptr<UsbTransferApi> api, bool start_immediately)
: impl_(std::make_unique<Impl>(
      context, handle, endpoint, payload_size, transfer_count, queue_capacity,
      std::move(api), start_immediately)) {}
AsyncUsbReceiver::~AsyncUsbReceiver() = default;
const std::vector<uint8_t> & AsyncUsbReceiver::ReadPayload() {return impl_->Read();}
int64_t AsyncUsbReceiver::LastPayloadHostNs() const
{
  std::lock_guard<std::mutex> lock(impl_->queue_mutex);
  return impl_->last_host_ns;
}
UsbReceiveStats AsyncUsbReceiver::Stats() const
{
  std::lock_guard<std::mutex> lock(impl_->mutex);
  std::lock_guard<std::mutex> queue_lock(impl_->queue_mutex);
  auto result = impl_->stats;
  result.queue_size = impl_->ready_count;
  result.pending_transfers = impl_->pending;
  return result;
}
bool AsyncUsbReceiver::TryStats(UsbReceiveStats & output) const
{
  std::unique_lock<std::mutex> lock(impl_->mutex, std::try_to_lock);
  if (!lock.owns_lock()) {return false;}
  std::unique_lock<std::mutex> queue_lock(impl_->queue_mutex, std::try_to_lock);
  if (!queue_lock.owns_lock()) {return false;}
  auto result = impl_->stats;
  result.queue_size = impl_->ready_count;
  result.pending_transfers = impl_->pending;
  output = result;
  return true;
}
void AsyncUsbReceiver::Stop() {impl_->Stop();}
void AsyncUsbReceiver::Start() {impl_->Start(true);}
void AsyncUsbReceiver::StartAsync() {impl_->Start(false);}
bool AsyncUsbReceiver::StopFor(std::chrono::milliseconds timeout) {return impl_->StopFor(timeout);}
void AsyncUsbReceiver::ValidateBounds(std::size_t size, unsigned count, unsigned capacity)
{
  if (count < 2 || count > 64 || capacity < count || capacity > 4096 || size < 12 ||
    size > 16U * 1024U * 1024U || (uint64_t(count) + capacity + 1) * size > 64U * 1024U * 1024U)
  {
    throw std::invalid_argument("invalid async USB bounds (maximum buffer budget: 64 MiB)");
  }
}
}  // namespace stereo_v4l2_camera
