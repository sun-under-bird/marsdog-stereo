// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include "stereo_v4l2_camera/async_usb_receiver.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <future>
#include <mutex>
#include <thread>
#include <vector>

namespace camera = stereo_v4l2_camera;

class FakeUsbTransfers : public camera::UsbTransferApi
{
public:
  int Submit(libusb_transfer * transfer) noexcept override
  {
    if (submit_delay_ms.load()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(submit_delay_ms.load()));
    }
    std::unique_lock<std::mutex> lock(mutex);
    if (transfer->timeout != 0) {++finite_timeout_submissions;}
    if (++submissions == fail_submission) {return LIBUSB_ERROR_IO;}
    if (submissions == blocked_submission) {
      submission_blocked = true;
      changed.notify_all();
      changed.wait(lock, [this]() {return release_submission;});
      submission_blocked = false;
    }
    pending.push_back(transfer);
    changed.notify_all();
    return 0;
  }
  int Cancel(libusb_transfer * transfer) noexcept override
  {
    while (block_cancel.load()) {std::this_thread::sleep_for(std::chrono::milliseconds(1));}
    std::lock_guard<std::mutex> lock(mutex);
    const auto it = std::find(pending.begin(), pending.end(), transfer);
    if (it == pending.end()) {return LIBUSB_ERROR_NOT_FOUND;}
    ++cancellations;
    if (!deliver_cancel_callbacks) {return cancel_result;}
    pending.erase(it);
    events.push_back({transfer, LIBUSB_TRANSFER_CANCELLED, 0, 0});
    changed.notify_all();
    return 0;
  }
  int HandleEvents(libusb_context *) noexcept override
  {
    Event event{};
    {
      std::unique_lock<std::mutex> lock(mutex);
      changed.wait_for(lock, std::chrono::milliseconds(2), [this]() {return !events.empty();});
      if (events.empty()) {return 0;}
      event = events.front();
      events.pop_front();
    }
    event.transfer->status = event.status;
    event.transfer->actual_length = event.length;
    if (event.length > 0) {std::fill_n(event.transfer->buffer, event.length, event.value);}
    event.transfer->callback(event.transfer);
    {
      std::lock_guard<std::mutex> lock(mutex);
      ++callbacks;
      changed.notify_all();
    }
    return 0;
  }
  bool WaitPending(std::size_t count)
  {
    std::unique_lock<std::mutex> lock(mutex);
    return changed.wait_for(
      lock, std::chrono::seconds(1), [this, count]() {
        return pending.size() == count;
      });
  }
  bool WaitCallbacks(unsigned count)
  {
    std::unique_lock<std::mutex> lock(mutex);
    return changed.wait_for(
      lock, std::chrono::seconds(1), [this, count]() {
        return callbacks >= count;
      });
  }
  void Complete(
    std::size_t index, uint8_t value, int length = 32,
    libusb_transfer_status status = LIBUSB_TRANSFER_COMPLETED)
  {
    std::lock_guard<std::mutex> lock(mutex);
    if (index >= pending.size()) {throw std::out_of_range("fake pending request");}
    auto * transfer = pending[index];
    pending.erase(pending.begin() + index);
    events.push_back({transfer, status, length, value});
    changed.notify_all();
  }

  unsigned fail_submission{0};
  bool deliver_cancel_callbacks{true};
  int cancel_result{0};
  unsigned cancellations{0};  // Read only after StopFor has completed.
  std::atomic<bool> block_cancel{false};
  std::atomic<unsigned> submit_delay_ms{0};

  unsigned SubmissionCount()
  {
    std::lock_guard<std::mutex> lock(mutex);
    return submissions;
  }
  unsigned FiniteTimeoutSubmissions()
  {
    std::lock_guard<std::mutex> lock(mutex);
    return finite_timeout_submissions;
  }
  void BlockNextSubmission()
  {
    std::lock_guard<std::mutex> lock(mutex);
    blocked_submission = submissions + 1;
    release_submission = false;
  }
  bool WaitForBlockedSubmission()
  {
    std::unique_lock<std::mutex> lock(mutex);
    return changed.wait_for(
      lock, std::chrono::seconds(1), [this]() {return submission_blocked;});
  }
  void ReleaseBlockedSubmission()
  {
    std::lock_guard<std::mutex> lock(mutex);
    release_submission = true;
    changed.notify_all();
  }

private:
  struct Event
  {
    libusb_transfer * transfer;
    libusb_transfer_status status;
    int length;
    uint8_t value;
  };
  std::mutex mutex;
  std::condition_variable changed;
  std::vector<libusb_transfer *> pending;
  std::deque<Event> events;
  unsigned submissions{0}, callbacks{0}, finite_timeout_submissions{0};
  unsigned blocked_submission{0};
  bool submission_blocked{false}, release_submission{false};
};

TEST(AsyncUsbReceiver, DeliversSubmissionOrderWhenCallbacksArriveOutOfOrder)
{
  auto api = std::make_shared<FakeUsbTransfers>();
  camera::AsyncUsbReceiver receiver(nullptr, nullptr, 0x83, 64, 4, 8, api);
  ASSERT_TRUE(api->WaitPending(4));
  api->Complete(1, 22);
  ASSERT_TRUE(api->WaitCallbacks(1));
  api->Complete(0, 11);
  ASSERT_TRUE(api->WaitCallbacks(2));
  const auto & first = receiver.ReadPayload();
  ASSERT_EQ(first.size(), 32U);
  EXPECT_TRUE(std::all_of(first.begin(), first.end(), [](auto v) {return v == 11;}));
  EXPECT_GT(receiver.LastPayloadHostNs(), 0);
  EXPECT_EQ(receiver.ReadPayload().at(0), 22);
  EXPECT_EQ(receiver.Stats().out_of_order_callbacks, 1U);
  EXPECT_EQ(receiver.Stats().pending_low_water, 2U);
  receiver.Stop();
  EXPECT_TRUE(api->WaitPending(0));
}

TEST(AsyncUsbReceiver, ReportsSubmissionAndConsumerDelayWithoutChangingPayloads)
{
  auto api = std::make_shared<FakeUsbTransfers>();
  camera::AsyncUsbReceiver receiver(nullptr, nullptr, 0x83, 64, 2, 8, api);
  api->submit_delay_ms.store(15);
  api->Complete(0, 42);
  ASSERT_TRUE(api->WaitCallbacks(1));
  std::this_thread::sleep_for(std::chrono::milliseconds(15));
  EXPECT_EQ(receiver.ReadPayload().at(0), 42);
  const auto stats = receiver.Stats();
  EXPECT_GE(stats.submit_call_max_us, 10000U);
  EXPECT_GE(stats.consumer_queue_wait_max_us, 20000U);
  EXPECT_EQ(stats.errors, 0U);
  EXPECT_EQ(stats.queue_overflows, 0U);
}

TEST(AsyncUsbReceiver, ReadsQueuedPayloadWhileResubmissionIsBlocked)
{
  auto api = std::make_shared<FakeUsbTransfers>();
  camera::AsyncUsbReceiver receiver(nullptr, nullptr, 0x83, 64, 2, 8, api);
  ASSERT_TRUE(api->WaitPending(2));
  api->BlockNextSubmission();
  api->Complete(0, 42);
  const bool blocked = api->WaitForBlockedSubmission();
  if (!blocked) {api->ReleaseBlockedSubmission();}
  ASSERT_TRUE(blocked);
  auto reader = std::async(
    std::launch::async, [&receiver]() {
      camera::UsbReceiveStats snapshot;
      snapshot.payloads = 123;
      snapshot.queue_size = 456;
      snapshot.payload_buffer_size = 789;
      const bool snapshot_unavailable = !receiver.TryStats(snapshot) &&
      snapshot.payloads == 123 && snapshot.queue_size == 456 &&
      snapshot.payload_buffer_size == 789;
      const auto & payload = receiver.ReadPayload();
      return snapshot_unavailable && payload.size() == 32U && receiver.LastPayloadHostNs() > 0 &&
      std::all_of(payload.begin(), payload.end(), [](auto value) {return value == 42;});
    });
  const auto status = reader.wait_for(std::chrono::seconds(1));
  // Always release before asserting, so the old implementation fails without
  // leaving a blocked callback or future that would hang receiver destruction.
  api->ReleaseBlockedSubmission();
  ASSERT_EQ(status, std::future_status::ready);
  EXPECT_TRUE(reader.get());
  ASSERT_TRUE(api->WaitCallbacks(1));
  receiver.Stop();  // Quiesce transfer-state updates before checking a successful try-lock.
  camera::UsbReceiveStats snapshot;
  ASSERT_TRUE(receiver.TryStats(snapshot));
  const auto stats = receiver.Stats();
  EXPECT_EQ(snapshot.payloads, stats.payloads);
  EXPECT_EQ(snapshot.bytes, stats.bytes);
  EXPECT_EQ(snapshot.payload_buffer_size, stats.payload_buffer_size);
  EXPECT_EQ(snapshot.queue_size, stats.queue_size);
  EXPECT_EQ(snapshot.queue_high_water, stats.queue_high_water);
  EXPECT_EQ(snapshot.pending_transfers, stats.pending_transfers);
  EXPECT_EQ(stats.payload_buffer_size, 64U);
  EXPECT_EQ(stats.queue_size, 0U);
  EXPECT_EQ(stats.payloads, 1U);
  EXPECT_EQ(stats.errors, 0U);
  EXPECT_EQ(stats.queue_overflows, 0U);
  EXPECT_TRUE(api->WaitPending(0));
}

TEST(AsyncUsbReceiver, ConsumerBufferRemainsUnchangedWhileOtherRequestsComplete)
{
  auto api = std::make_shared<FakeUsbTransfers>();
  camera::AsyncUsbReceiver receiver(nullptr, nullptr, 0x83, 64, 2, 8, api);
  api->Complete(0, 17);
  const auto & held = receiver.ReadPayload();
  auto * address = held.data();
  for (unsigned i = 0; i < 5; ++i) {
    ASSERT_TRUE(api->WaitPending(2));
    api->Complete(0, static_cast<uint8_t>(30 + i));
    ASSERT_TRUE(api->WaitCallbacks(i + 2));
  }
  EXPECT_EQ(held.data(), address);
  EXPECT_TRUE(std::all_of(held.begin(), held.end(), [](auto v) {return v == 17;}));
  for (unsigned i = 0; i < 5; ++i) {
    EXPECT_EQ(receiver.ReadPayload().at(0), 30 + i);
  }
}

TEST(AsyncUsbReceiver, QueueOverflowFailsRatherThanOverwritingImuPayloads)
{
  auto api = std::make_shared<FakeUsbTransfers>();
  camera::AsyncUsbReceiver receiver(nullptr, nullptr, 0x83, 64, 2, 2, api);
  for (unsigned i = 0; i < 3; ++i) {
    ASSERT_TRUE(api->WaitPending(2));
    api->Complete(0, 42);
    ASSERT_TRUE(api->WaitCallbacks(i + 1));
  }
  EXPECT_THROW(receiver.ReadPayload(), std::runtime_error);
  EXPECT_EQ(receiver.Stats().queue_overflows, 1U);
  EXPECT_EQ(receiver.Stats().queue_high_water, 2U);
  receiver.Stop();
  EXPECT_TRUE(api->WaitPending(0));
}

TEST(AsyncUsbReceiver, PartialTimeoutFaultsAndCancelsOtherRequests)
{
  auto api = std::make_shared<FakeUsbTransfers>();
  camera::AsyncUsbReceiver receiver(nullptr, nullptr, 0x83, 64, 4, 8, api);
  api->Complete(0, 1, 7, LIBUSB_TRANSFER_TIMED_OUT);
  EXPECT_THROW(receiver.ReadPayload(), std::runtime_error);
  receiver.Stop();
  EXPECT_TRUE(api->WaitPending(0));
  EXPECT_EQ(receiver.Stats().payloads, 0U);
}

TEST(AsyncUsbReceiver, EmptyUsbTimeoutFailsWithoutResubmitting)
{
  auto api = std::make_shared<FakeUsbTransfers>();
  camera::AsyncUsbReceiver receiver(nullptr, nullptr, 0x83, 64, 2, 8, api);
  api->Complete(0, 0, 0, LIBUSB_TRANSFER_TIMED_OUT);
  EXPECT_THROW(receiver.ReadPayload(), std::runtime_error);
  receiver.Stop();
  EXPECT_TRUE(api->WaitPending(0));
  EXPECT_EQ(api->SubmissionCount(), 2U);
  EXPECT_EQ(receiver.Stats().idle_timeouts, 1U);
  EXPECT_EQ(receiver.Stats().errors, 1U);
  EXPECT_EQ(receiver.Stats().payloads, 0U);
}

TEST(AsyncUsbReceiver, ConsumerIdleWaitKeepsUsbRequestsPendingUntilDataOrExplicitStop)
{
  auto api = std::make_shared<FakeUsbTransfers>();
  camera::AsyncUsbReceiver receiver(nullptr, nullptr, 0x83, 64, 2, 8, api);
  ASSERT_TRUE(api->WaitPending(2));
  EXPECT_EQ(api->FiniteTimeoutSubmissions(), 0U);
  auto reader = std::async(
    std::launch::async, [&receiver]() {return receiver.ReadPayload().empty();});
  ASSERT_EQ(reader.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  EXPECT_TRUE(reader.get());
  EXPECT_EQ(api->SubmissionCount(), 2U);
  EXPECT_TRUE(api->WaitPending(2));
  EXPECT_EQ(receiver.Stats().idle_timeouts, 0U);
  api->Complete(0, 77);
  EXPECT_EQ(receiver.ReadPayload().at(0), 77);
  EXPECT_EQ(api->FiniteTimeoutSubmissions(), 0U);
  receiver.Stop();
  EXPECT_TRUE(api->WaitPending(0));
}

TEST(AsyncUsbReceiver, DeviceDisappearanceFailsAndDrainsOutstandingRequests)
{
  auto api = std::make_shared<FakeUsbTransfers>();
  camera::AsyncUsbReceiver receiver(nullptr, nullptr, 0x83, 64, 4, 8, api);
  api->Complete(0, 0, 0, LIBUSB_TRANSFER_NO_DEVICE);
  EXPECT_THROW(receiver.ReadPayload(), std::runtime_error);
  receiver.Stop();
  EXPECT_TRUE(api->WaitPending(0));
  EXPECT_TRUE(api->WaitCallbacks(4));
  EXPECT_TRUE(receiver.Stats().device_disconnected);
}

TEST(AsyncUsbReceiver, DeferredStartAllocatesWithoutSubmittingRequests)
{
  auto api = std::make_shared<FakeUsbTransfers>();
  camera::AsyncUsbReceiver receiver(nullptr, nullptr, 0x83, 64, 2, 8, api, false);
  EXPECT_EQ(api->SubmissionCount(), 0U);
  receiver.Start();
  ASSERT_TRUE(api->WaitPending(2));
  EXPECT_THROW(receiver.Start(), std::logic_error);
  EXPECT_TRUE(receiver.StopFor(std::chrono::seconds(1)));
  EXPECT_THROW(receiver.Start(), std::logic_error);
}

TEST(AsyncUsbReceiver, ResubmissionFailureInvalidatesTheCurrentStream)
{
  auto api = std::make_shared<FakeUsbTransfers>();
  api->fail_submission = 3;
  camera::AsyncUsbReceiver receiver(nullptr, nullptr, 0x83, 64, 2, 8, api);
  api->Complete(0, 9);
  ASSERT_TRUE(api->WaitCallbacks(1));  // Observe the completed submit failure before reading.
  EXPECT_THROW(receiver.ReadPayload(), std::runtime_error);
  receiver.Stop();
  EXPECT_TRUE(api->WaitPending(0));
  EXPECT_EQ(receiver.Stats().errors, 1U);
}

TEST(AsyncUsbReceiver, StopWakesReaderAndDrainsCancellationCallbacks)
{
  auto api = std::make_shared<FakeUsbTransfers>();
  camera::AsyncUsbReceiver receiver(nullptr, nullptr, 0x83, 64, 4, 8, api);
  auto reader = std::async(
    std::launch::async, [&receiver]() {
      try {
        receiver.ReadPayload();
      } catch (const std::runtime_error &) {
        return true;
      }
      return false;
    });
  receiver.Stop();
  ASSERT_EQ(reader.wait_for(std::chrono::seconds(1)), std::future_status::ready);
  EXPECT_TRUE(reader.get());
  EXPECT_TRUE(api->WaitCallbacks(4));
  EXPECT_TRUE(api->WaitPending(0));
}

TEST(AsyncUsbReceiver, StartupFailureDrainsAlreadySubmittedTransfers)
{
  auto api = std::make_shared<FakeUsbTransfers>();
  api->fail_submission = 3;
  camera::AsyncUsbReceiver receiver(nullptr, nullptr, 0x83, 64, 4, 8, api);
  EXPECT_THROW(receiver.ReadPayload(), std::runtime_error);
  EXPECT_TRUE(receiver.StopFor(std::chrono::seconds(1)));
  EXPECT_TRUE(api->WaitPending(0));
  EXPECT_TRUE(api->WaitCallbacks(2));
}

TEST(AsyncUsbReceiver, CancelErrorKeepsPendingTransfersAliveWithoutRetrying)
{
  auto api = std::make_shared<FakeUsbTransfers>();
  api->deliver_cancel_callbacks = false;
  api->cancel_result = LIBUSB_ERROR_IO;
  camera::AsyncUsbReceiver receiver(nullptr, nullptr, 0x83, 64, 2, 8, api);
  EXPECT_FALSE(receiver.StopFor(std::chrono::milliseconds(20)));
  EXPECT_EQ(receiver.Stats().cancel_error, LIBUSB_ERROR_IO);
  EXPECT_EQ(receiver.Stats().pending_transfers, 2U);
  api->Complete(0, 0, 0, LIBUSB_TRANSFER_CANCELLED);
  api->Complete(0, 0, 0, LIBUSB_TRANSFER_CANCELLED);
  EXPECT_TRUE(receiver.StopFor(std::chrono::seconds(1)));
  EXPECT_EQ(api->cancellations, 2U);
}

TEST(AsyncUsbReceiver, SuccessfulCancelWithoutCallbackTimesOutWithoutFreeingRequests)
{
  auto api = std::make_shared<FakeUsbTransfers>();
  api->deliver_cancel_callbacks = false;
  camera::AsyncUsbReceiver receiver(nullptr, nullptr, 0x83, 64, 2, 8, api);
  EXPECT_FALSE(receiver.StopFor(std::chrono::milliseconds(20)));
  EXPECT_EQ(receiver.Stats().cancel_error, 0);
  EXPECT_EQ(receiver.Stats().pending_transfers, 2U);
  api->Complete(0, 0, 0, LIBUSB_TRANSFER_CANCELLED);
  api->Complete(0, 0, 0, LIBUSB_TRANSFER_CANCELLED);
  EXPECT_TRUE(receiver.StopFor(std::chrono::seconds(1)));
}

TEST(AsyncUsbReceiver, BlockedResubmissionDoesNotHoldTheStopDeadline)
{
  auto api = std::make_shared<FakeUsbTransfers>();
  camera::AsyncUsbReceiver receiver(nullptr, nullptr, 0x83, 64, 2, 8, api);
  ASSERT_TRUE(api->WaitPending(2));
  api->BlockNextSubmission();
  api->Complete(0, 42);
  const bool blocked = api->WaitForBlockedSubmission();
  if (!blocked) {api->ReleaseBlockedSubmission();}
  ASSERT_TRUE(blocked);

  auto stopped = std::async(
    std::launch::async, [&receiver]() {return receiver.StopFor(std::chrono::milliseconds(30));});
  const auto status = stopped.wait_for(std::chrono::milliseconds(300));
  if (status == std::future_status::ready) {
    EXPECT_THROW(receiver.ReadPayload(), std::runtime_error);
  }
  api->ReleaseBlockedSubmission();
  EXPECT_EQ(status, std::future_status::ready);
  EXPECT_FALSE(stopped.get());
  EXPECT_TRUE(receiver.StopFor(std::chrono::seconds(1)));
  EXPECT_TRUE(api->WaitPending(0));
  EXPECT_EQ(api->cancellations, 2U);
  EXPECT_EQ(api->SubmissionCount(), 3U);
}

TEST(AsyncUsbReceiver, BlockingCancelDoesNotHoldTheStopDeadlineMutex)
{
  auto api = std::make_shared<FakeUsbTransfers>();
  api->block_cancel.store(true);
  camera::AsyncUsbReceiver receiver(nullptr, nullptr, 0x83, 64, 2, 8, api);
  auto stopper = std::async(
    std::launch::async, [&receiver]() {
      return receiver.StopFor(std::chrono::milliseconds(20));
    });
  const auto status = stopper.wait_for(std::chrono::seconds(1));
  api->block_cancel.store(false);  // Always unblock, including on a regression.
  EXPECT_EQ(status, std::future_status::ready);
  EXPECT_FALSE(stopper.get());
  EXPECT_TRUE(receiver.StopFor(std::chrono::seconds(1)));
}

TEST(AsyncUsbReceiver, RejectsUnboundedAllocationWithoutAccessingHardware)
{
  EXPECT_THROW(
    camera::AsyncUsbReceiver(nullptr, nullptr, 0x83, 64, 1, 8), std::invalid_argument);
  EXPECT_THROW(
    camera::AsyncUsbReceiver(nullptr, nullptr, 0x83, 64, 8, 4), std::invalid_argument);
  EXPECT_THROW(
    camera::AsyncUsbReceiver(nullptr, nullptr, 0x83, 16 * 1024 * 1024, 2, 2),
    std::invalid_argument);
}
