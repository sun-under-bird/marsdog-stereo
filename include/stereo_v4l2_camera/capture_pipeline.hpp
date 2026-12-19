// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
#ifndef STEREO_V4L2_CAMERA__CAPTURE_PIPELINE_HPP_
#define STEREO_V4L2_CAMERA__CAPTURE_PIPELINE_HPP_

#include <algorithm>
#include <array>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <utility>
#include <vector>

#if defined(__ARM_NEON)
#include <arm_neon.h>
#elif defined(__SSE2__)
#include <emmintrin.h>
#endif

namespace stereo_v4l2_camera
{
// A lease retains the pool state, including buffers, until the last user releases it.
// Borrowing never grows the pool and returning an object preserves its vector capacity.
template<typename T>
class BufferPool
{
  struct State
  {
    std::mutex mutex;
    std::vector<std::unique_ptr<T>> objects;
    std::vector<T *> free;
  };

public:
  explicit BufferPool(std::size_t count, const std::function<void(T &)> & initialize)
  : state_(std::make_shared<State>())
  {
    if (count == 0) {throw std::invalid_argument("buffer pool must not be empty");}
    state_->objects.reserve(count);
    state_->free.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
      auto item = std::make_unique<T>();
      initialize(*item);
      state_->free.push_back(item.get());
      state_->objects.push_back(std::move(item));
    }
  }

  std::shared_ptr<T> TryAcquire()
  {
    T * item = nullptr;
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      if (state_->free.empty()) {return {};}
      item = state_->free.back();
      state_->free.pop_back();
    }
    return std::shared_ptr<T>(
      item, [state = state_](T * returned) {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->free.push_back(returned);
      });
  }

  std::size_t Available() const
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    return state_->free.size();
  }

private:
  std::shared_ptr<State> state_;
};

// FIFO for IMU/metadata batches. A full queue is an explicit fault, never overwrite.
template<typename T>
class BoundedQueue
{
public:
  explicit BoundedQueue(std::size_t capacity)
  : items_(capacity)
  {
    if (capacity == 0) {throw std::invalid_argument("queue must not be empty");}
  }

  bool TryPush(T item)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (closed_ || size_ == items_.size()) {return false;}
      items_[(head_ + size_) % items_.size()] = std::move(item);
      ++size_;
    }
    ready_.notify_one();
    return true;
  }

  bool WaitPop(T & item)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    ready_.wait(lock, [this]() {return closed_ || size_ != 0;});
    if (size_ == 0) {return false;}
    item = std::move(items_[head_]);
    items_[head_] = T{};
    head_ = (head_ + 1) % items_.size();
    --size_;
    return true;
  }

  void Close()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      closed_ = true;
      for (auto & item : items_) {item = T{};}
      size_ = 0;
    }
    ready_.notify_all();
  }

  std::size_t Size() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return size_;
  }

private:
  std::vector<T> items_;
  std::size_t head_{0};
  std::size_t size_{0};
  bool closed_{false};
  mutable std::mutex mutex_;
  std::condition_variable ready_;
};

inline void ExtractYuyvLuma(const uint8_t * source, uint8_t * output, uint32_t count)
{
  uint32_t col = 0;
#if defined(__ARM_NEON)
  for (; col + 16 <= count; col += 16) {
    vst1q_u8(output + col, vld2q_u8(source + col * 2).val[0]);
  }
#elif defined(__SSE2__)
  const auto mask = _mm_set1_epi16(255);
  for (; col + 16 <= count; col += 16) {
    const auto a = _mm_loadu_si128(reinterpret_cast<const __m128i *>(source + col * 2));
    const auto b = _mm_loadu_si128(reinterpret_cast<const __m128i *>(source + col * 2 + 16));
    _mm_storeu_si128(
      reinterpret_cast<__m128i *>(output + col),
      _mm_packus_epi16(_mm_and_si128(a, mask), _mm_and_si128(b, mask)));
  }
#endif
  for (; col < count; ++col) {
    output[col] = source[col * 2];
  }
}

// Reverse the Y samples as they are extracted. Keep chroma pairs intact in the source.
inline void ExtractReversedYuyvLuma(const uint8_t * source, uint8_t * output, uint32_t count)
{
  uint32_t col = 0;
#if defined(__ARM_NEON)
  for (; col + 16 <= count; col += 16) {
    const auto y = vrev64q_u8(vld2q_u8(source + col * 2).val[0]);
    vst1q_u8(output + count - col - 16, vextq_u8(y, y, 8));
  }
#endif
  for (; col < count; ++col) {
    output[count - col - 1] = source[col * 2];
  }
}

// No color conversion, resampling, or alteration of the camera's luminance bytes.
inline void SplitYuyvLuma(
  const uint8_t * source, std::size_t source_size, uint32_t width, uint32_t height,
  uint32_t stride, bool swap, uint8_t * left, uint8_t * right, std::size_t output_size,
  bool rotate_180 = false)
{
  if (!source || !left || !right || width < 2 || width % 2 || height == 0 ||
    stride < uint64_t(width) * 2 || source_size < uint64_t(stride) * height ||
    output_size < uint64_t(width / 2) * height)
  {
    throw std::invalid_argument("invalid YUYV stereo buffer dimensions");
  }
  const auto half = width / 2;
  for (uint32_t row = 0; row < height; ++row) {
    const auto * first = source + std::size_t(row) * stride;
    const auto * second = first + std::size_t(half) * 2;
    const auto * left_source = swap ? second : first;
    const auto * right_source = swap ? first : second;
    const auto offset = std::size_t(rotate_180 ? height - row - 1 : row) * half;
    if (rotate_180) {
      ExtractReversedYuyvLuma(left_source, left + offset, half);
      ExtractReversedYuyvLuma(right_source, right + offset, half);
    } else {
      ExtractYuyvLuma(left_source, left + offset, half);
      ExtractYuyvLuma(right_source, right + offset, half);
    }
  }
}

// Bounded recent timing window; diagnostics sort a copy, outside the hot-path lock.
class StageTiming
{
public:
  struct Snapshot
  {
    uint64_t count{0};
    uint64_t mean_us{0};
    uint64_t p99_us{0};
    uint64_t max_us{0};
  };

  void Observe(uint64_t microseconds)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    values_[count_ % values_.size()] = microseconds;
    ++count_;
    sum_ += microseconds;
    max_ = std::max(max_, microseconds);
  }

  Snapshot Read() const
  {
    std::array<uint64_t, 256> values;
    Snapshot result;
    std::size_t size;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      values = values_;
      result.count = count_;
      result.mean_us = count_ ? sum_ / count_ : 0;
      result.max_us = max_;
      size = std::min<uint64_t>(count_, values_.size());
    }
    if (size) {
      std::sort(values.begin(), values.begin() + size);
      result.p99_us = values[(size * 99 - 1) / 100];
    }
    return result;
  }

private:
  mutable std::mutex mutex_;
  std::array<uint64_t, 256> values_{};
  uint64_t count_{0};
  uint64_t sum_{0};
  uint64_t max_{0};
};
}  // namespace stereo_v4l2_camera
#endif  // STEREO_V4L2_CAMERA__CAPTURE_PIPELINE_HPP_
