// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include "stereo_v4l2_camera/capture_pipeline.hpp"

#include <atomic>
#include <chrono>
#include <future>
#include <thread>
#include <vector>

namespace camera = stereo_v4l2_camera;

TEST(CapturePipeline, YuyvPreservesEveryLumaByteIncludingPaddingAndSwap)
{
  constexpr unsigned width = 10, height = 3, stride = 24;
  std::vector<uint8_t> input(stride * height, 253), left(15), right(15);
  for (unsigned row = 0; row < height; ++row) {
    for (unsigned col = 0; col < width; ++col) {
      input[row * stride + col * 2] = row * width + col;
    }
  }
  for (bool swap : {false, true}) {
    camera::SplitYuyvLuma(
      input.data(), input.size(), width, height, stride, swap,
      left.data(), right.data(), left.size());
    for (unsigned row = 0; row < height; ++row) {
      for (unsigned col = 0; col < width / 2; ++col) {
        EXPECT_EQ(left[row * 5 + col], row * width + col + (swap ? 5 : 0));
        EXPECT_EQ(right[row * 5 + col], row * width + col + (swap ? 0 : 5));
      }
    }
  }
}

TEST(CapturePipeline, RotatesEachEyeIndependentlyIncludingNeonBlocksTailAndPadding)
{
  for (unsigned half : {2U, 16U, 35U, 640U}) {
    const unsigned stride = half * 4 + 12;
    constexpr unsigned height = 3;
    std::vector<uint8_t> input(stride * height, 253), left(half * height), right(half * height);
    for (unsigned row = 0; row < height; ++row) {
      for (unsigned col = 0; col < half * 2; ++col) {
        input[row * stride + col * 2] = (row * 37 + col) % 127 + (col >= half ? 128 : 0);
      }
    }
    for (bool swap : {false, true}) {
      camera::SplitYuyvLuma(
        input.data(), input.size(), half * 2, height, stride, swap,
        left.data(), right.data(), left.size(), true);
      for (unsigned i = 0; i < left.size(); ++i) {
        const auto src = (height - 1 - i / half) * stride + (half - 1 - i % half) * 2;
        EXPECT_EQ(left[i], input[src + (swap ? half * 2 : 0)]);
        EXPECT_EQ(right[i], input[src + (swap ? 0 : half * 2)]);
      }
    }
  }
}

TEST(CapturePipeline, RejectsTruncatedAndUndersizedImagesBeforeWriting)
{
  std::vector<uint8_t> input(32), output(8, 42);
  EXPECT_THROW(
    camera::SplitYuyvLuma(
      input.data(), 31, 8, 2, 16, false, output.data(), output.data(), 8),
    std::invalid_argument);
  EXPECT_THROW(
    camera::SplitYuyvLuma(
      input.data(), 32, 8, 2, 16, false, output.data(), output.data(), 7),
    std::invalid_argument);
  EXPECT_EQ(output, std::vector<uint8_t>(8, 42));
}

TEST(CapturePipeline, PoolRetainsCapacityAndDoesNotReuseALiveLease)
{
  camera::BufferPool<std::vector<uint8_t>> pool(2, [](auto & v) {v.resize(4096);});
  auto first = pool.TryAcquire();
  auto second = pool.TryAcquire();
  ASSERT_TRUE(first && second);
  EXPECT_FALSE(pool.TryAcquire());
  auto * address = first->data();
  first->at(9) = 71;
  auto alias = first;
  first.reset();
  EXPECT_FALSE(pool.TryAcquire());
  alias.reset();
  auto returned = pool.TryAcquire();
  EXPECT_EQ(returned->data(), address);
  EXPECT_EQ(returned->at(9), 71);
}

TEST(CapturePipeline, LeaseCanOutlivePoolOwner)
{
  std::shared_ptr<std::vector<uint8_t>> lease;
  {
    camera::BufferPool<std::vector<uint8_t>> pool(1, [](auto & v) {v.resize(128, 7);});
    lease = pool.TryAcquire();
  }
  EXPECT_EQ(lease->at(127), 7);
  lease.reset();
}

TEST(CapturePipeline, FullImuQueueRefusesOverwriteAndPreservesFifoOrder)
{
  camera::BoundedQueue<int> queue(2);
  EXPECT_TRUE(queue.TryPush(11));
  EXPECT_TRUE(queue.TryPush(12));
  EXPECT_FALSE(queue.TryPush(13));
  int value = 0;
  EXPECT_TRUE(queue.WaitPop(value));
  EXPECT_EQ(value, 11);
  EXPECT_TRUE(queue.WaitPop(value));
  EXPECT_EQ(value, 12);
  queue.Close();
  EXPECT_FALSE(queue.WaitPop(value));
  EXPECT_FALSE(queue.TryPush(14));
}

TEST(CapturePipeline, CloseWakesAnIdleConsumer)
{
  camera::BoundedQueue<int> queue(2);
  auto consumer = std::async(
    std::launch::async, [&queue]() {
      int value = 0;
      return queue.WaitPop(value);
    });
  queue.Close();
  ASSERT_EQ(consumer.wait_for(std::chrono::seconds(1)), std::future_status::ready);
  EXPECT_FALSE(consumer.get());
}

TEST(CapturePipeline, ConcurrentBatchesRetainEverySampleInOrder)
{
  camera::BoundedQueue<int> queue(8);
  std::atomic<unsigned> received{0};
  std::thread consumer([&]() {
      int value;
      for (int expected = 0; expected < 10000; ++expected) {
        if (!queue.WaitPop(value) || value != expected) {return;}
        ++received;
      }
    });
  for (int i = 0; i < 10000; ++i) {
    while (!queue.TryPush(i)) {std::this_thread::yield();}
  }
  consumer.join();
  EXPECT_EQ(received.load(), 10000U);
  queue.Close();
}

TEST(CapturePipeline, TimingWindowHasBoundedRecentPercentiles)
{
  camera::StageTiming timing;
  for (unsigned i = 0; i < 512; ++i) {
    timing.Observe(i);
  }
  const auto snapshot = timing.Read();
  EXPECT_EQ(snapshot.count, 512U);
  EXPECT_EQ(snapshot.mean_us, 255U);
  EXPECT_EQ(snapshot.max_us, 511U);
  EXPECT_EQ(snapshot.p99_us, 509U);
}
