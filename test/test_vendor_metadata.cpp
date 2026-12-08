// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include "stereo_v4l2_camera/vendor_metadata.hpp"

#include <array>
#include <cstring>
#include <string>
#include <vector>

namespace camera = stereo_v4l2_camera;
namespace
{
std::array<uint8_t, 1024> Block(const std::string & text)
{
  std::array<uint8_t, 1024> block{};
  if (text.size() >= block.size()) {throw std::runtime_error("test text too long");}
  std::copy(text.begin(), text.end(), block.begin());
  return block;
}
const std::string kHeader = "$FID-1024 expTime-8333 PTS-15.123456 $";
const std::string kRow = "$15.124100,-12,30,5,120,-40,16500,6800$\n";
camera::VendorMetadata Parse(const std::string & text)
{
  const auto block = Block(text);
  return camera::ParseVendorMetadata(block.data(), block.size());
}
camera::VendorMetadata Frame(uint64_t id, int64_t pts)
{
  camera::VendorMetadata result;
  result.frame_id = id;
  result.exposure_us = 7813;
  result.timestamp_us = pts;
  camera::RawImuSample sample;
  sample.timestamp_us = pts + 1000;
  result.samples = {sample};
  return result;
}
std::vector<std::vector<uint8_t>> Payloads(const std::string & text, uint32_t pts = 123)
{
  const auto block = Block(text);
  std::vector<std::vector<uint8_t>> result;
  std::size_t offset = 0;
  for (const auto length : {255, 255, 255, 255, 64}) {
    std::vector<uint8_t> payload(length + 1, 0);
    payload[0] = length;
    payload[1] = length == 64 ? 0x8e : 0x8c;
    for (unsigned i = 0; i < 4; ++i) {
      payload[2 + i] = (pts >> (8 * i)) & 255;
    }
    std::copy(block.begin() + offset, block.begin() + offset + length - 12, payload.begin() + 12);
    offset += length - 12;
    payload.back() = static_cast<uint8_t>(result.size() + 1);
    result.push_back(std::move(payload));
  }
  return result;
}
}  // namespace

TEST(VendorPayloadAssembler, RecycledImageStorageRetainsCapacityAcrossCompletedFrames)
{
  camera::VendorPayloadAssembler assembler;
  assembler.ReserveImageBytes(4096);
  const auto payloads = Payloads(kHeader + kRow);
  std::optional<camera::UsbStereoFrame> completed;
  for (const auto & payload : payloads) {
    completed = assembler.Feed(payload.data(), payload.size(), 1234);
  }
  ASSERT_TRUE(completed);
  auto * address = completed->image.data();
  EXPECT_GE(completed->image.capacity(), 4096U);
  assembler.RecycleImageBuffer(std::move(completed->image));
  for (const auto & payload : payloads) {
    completed = assembler.Feed(payload.data(), payload.size(), 2345);
  }
  ASSERT_TRUE(completed);
  EXPECT_EQ(completed->image.data(), address);
  EXPECT_EQ(completed->image, (std::vector<uint8_t>{1, 2, 3, 4, 5}));
  EXPECT_EQ(completed->first_payload_host_ns, 2345);
}

TEST(VendorMetadata, ParsesDocumentFieldsAndWhitespaceSegments)
{
  const auto metadata = Parse(kHeader + kRow + "\r\n" + kRow);
  EXPECT_EQ(metadata.frame_id, 1024U);
  EXPECT_EQ(metadata.exposure_us, 8333U);
  EXPECT_EQ(metadata.timestamp_us, 15123456);
  ASSERT_EQ(metadata.samples.size(), 2U);
  EXPECT_EQ(metadata.samples.front().timestamp_us, 15124100);
  EXPECT_EQ(metadata.samples.front().gyro[0], -12);
  EXPECT_EQ(metadata.samples.front().accel[2], 16500);
  EXPECT_EQ(metadata.samples.front().temperature, 6800);
}

TEST(VendorMetadata, AcceptsWireIntegerBoundaries)
{
  const auto metadata = Parse(kHeader + "$15.124100,-32768,32767,0,32767,-32768,0,65535$");
  EXPECT_EQ(metadata.samples[0].gyro[0], -32768);
  EXPECT_EQ(metadata.samples[0].temperature, 65535);
}

TEST(VendorMetadata, ZeroAndTenRecordsAreLegalButElevenAreNot)
{
  EXPECT_TRUE(Parse(kHeader).samples.empty());
  std::string text = kHeader;
  for (int i = 0; i < 10; ++i) {
    text += kRow;
  }
  EXPECT_EQ(Parse(text).samples.size(), 10U);
  EXPECT_THROW(Parse(text + kRow), std::runtime_error);
}

TEST(VendorMetadata, RejectsMalformedFieldsAndIntegerOverflows)
{
  for (const auto & row : {
    "$15.12410,-12,30,5,120,-40,16500,6800$",    // Five microsecond digits.
    "$15.1241000,-12,30,5,120,-40,16500,6800$",
    "$15.124100,-32769,30,5,120,-40,16500,6800$",
    "$15.124100,32768,30,5,120,-40,16500,6800$",
    "$15.124100,-12,30,5,120,-40,16500,-1$",
    "$15.124100,-12,30,5,120,-40,16500,65536$",
    "$15.124100,,30,5,120,-40,16500,6800$",
    "$,-12,30,5,120,-40,16500,6800$",
    "$15.124100,-12,30,5,120,-40,16500$",
    "$15.124100,-12,30,5,120,-40,16500,6800,9$"})
  {
    EXPECT_THROW(Parse(kHeader + row), std::runtime_error) << row;
  }
  EXPECT_THROW(Parse("$FID--1 expTime-1 PTS-1.000000 $"), std::runtime_error);
  EXPECT_THROW(Parse("$FID-1 expTime-1 PTS-999999999999.000000 $"), std::runtime_error);
}

TEST(VendorMetadata, RejectsTruncationNonAsciiAndNonzeroPadding)
{
  auto data = Block(kHeader + kRow);
  EXPECT_THROW(camera::ParseVendorMetadata(data.data(), 1023), std::runtime_error);
  data.back() = 1;
  EXPECT_THROW(camera::ParseVendorMetadata(data.data(), data.size()), std::runtime_error);
  data = Block(kHeader);
  data[2] = 255;
  EXPECT_THROW(camera::ParseVendorMetadata(data.data(), data.size()), std::runtime_error);
  data.fill('X');
  EXPECT_THROW(camera::ParseVendorMetadata(data.data(), data.size()), std::runtime_error);
}

TEST(VendorMetadata, ExtendedBlockAcceptsTwentySamplesAndEnforcesItsBounds)
{
  std::string text = kHeader;
  for (unsigned i = 0; i < 20; ++i) {
    text += kRow;
  }
  std::vector<uint8_t> block(2048, 0);
  std::copy(text.begin(), text.end(), block.begin());
  const auto parsed = camera::ParseVendorMetadata(block.data(), block.size());
  ASSERT_EQ(parsed.samples.size(), 20U);
  EXPECT_EQ(parsed.samples.back().gyro[0], -12);
  std::copy(kRow.begin(), kRow.end(), block.begin() + text.size());
  EXPECT_THROW(camera::ParseVendorMetadata(block.data(), block.size()), std::runtime_error);
  std::fill(block.begin(), block.end(), 0);
  std::copy(text.begin(), text.end(), block.begin());
  block.back() = 1;
  EXPECT_THROW(camera::ParseVendorMetadata(block.data(), block.size()), std::runtime_error);
  EXPECT_THROW(camera::ParseVendorMetadata(block.data(), 2047), std::runtime_error);
}

namespace
{
std::vector<std::vector<uint8_t>> ExtendedPayloads(uint32_t pts = 123)
{
  std::vector<uint8_t> block(2048, 0);
  const auto text = kHeader + kRow;
  std::copy(text.begin(), text.end(), block.begin());
  std::vector<std::vector<uint8_t>> packets;
  std::size_t offset = 0;
  for (unsigned index = 0; index < 10; ++index) {
    const unsigned header = index < 8 ? 255 : (index == 8 ? 116 : 12);
    std::vector<uint8_t> packet(header + 1, 0);
    packet[0] = header;
    packet[1] = index == 9 ? 0x8e : 0x8c;
    for (unsigned i = 0; i < 4; ++i) {
      packet[2 + i] = (pts >> (8 * i)) & 255;
    }
    std::copy_n(block.begin() + offset, header - 12, packet.begin() + 12);
    offset += header - 12;
    packet.back() = index + 1;
    packets.push_back(std::move(packet));
  }
  return packets;
}
}  // namespace

TEST(VendorPayload, AlternatesLegacyAndExtendedBlocksWithoutLosingImageBytes)
{
  camera::VendorPayloadAssembler assembler;
  for (const bool extended : {false, true, false, true}) {
    const auto packets = extended ? ExtendedPayloads() : Payloads(kHeader + kRow);
    std::optional<camera::UsbStereoFrame> frame;
    for (const auto & packet : packets) {
      frame = assembler.Feed(packet.data(), packet.size(), 1234);
    }
    ASSERT_TRUE(frame);
    EXPECT_EQ(frame->first_payload_host_ns, 1234);
    EXPECT_EQ(frame->metadata_size, extended ? 2048U : 1024U);
    const auto parsed = camera::ParseVendorMetadata(
      frame->metadata.data(), extended ? 2048 : 1024);
    EXPECT_EQ(parsed.text, kHeader + kRow);
    const std::vector<uint8_t> expected = extended ?
      std::vector<uint8_t>{1, 2, 3, 4, 5, 6, 7, 8, 9, 10} :
    std::vector<uint8_t>{1, 2, 3, 4, 5};
    EXPECT_EQ(frame->image, expected);
  }
}

TEST(VendorPayload, EmptyNonEofHeadersPreserveMetadataAndImageArrivalTime)
{
  for (const bool extended : {false, true}) {
    camera::VendorPayloadAssembler assembler;
    const auto packets = extended ? ExtendedPayloads() : Payloads(kHeader + kRow);
    std::array<uint8_t, 12> empty{};
    std::copy_n(packets.front().begin(), empty.size(), empty.begin());
    empty[0] = empty.size();

    EXPECT_FALSE(assembler.Feed(empty.data(), empty.size(), 900));
    EXPECT_FALSE(assembler.Feed(packets.front().data(), packets.front().size(), 1000));
    EXPECT_FALSE(assembler.Feed(empty.data(), empty.size(), 1001));
    ++empty[2];  // An empty header must not establish a new frame's PTS.
    EXPECT_FALSE(assembler.Feed(empty.data(), empty.size(), 1002));

    std::optional<camera::UsbStereoFrame> frame;
    for (std::size_t i = 1; i < packets.size(); ++i) {
      frame = assembler.Feed(packets[i].data(), packets[i].size(), 1002 + i);
    }
    ASSERT_TRUE(frame);
    EXPECT_EQ(frame->first_payload_host_ns, 1000);
    EXPECT_EQ(frame->metadata_size, extended ? 2048U : 1024U);
    const auto parsed = camera::ParseVendorMetadata(frame->metadata.data(), frame->metadata_size);
    EXPECT_EQ(parsed.text, kHeader + kRow);
    const std::vector<uint8_t> expected = extended ?
      std::vector<uint8_t>{1, 2, 3, 4, 5, 6, 7, 8, 9, 10} :
    std::vector<uint8_t>{1, 2, 3, 4, 5};
    EXPECT_EQ(frame->image, expected);
    EXPECT_EQ(assembler.IncompleteFrameCount(), 0U);
  }
}

TEST(VendorPayload, EmptyEofStillFinishesOnlyACompleteFrame)
{
  camera::VendorPayloadAssembler assembler;
  const auto packets = ExtendedPayloads();
  std::array<uint8_t, 12> eof{};
  std::copy_n(packets.back().begin(), eof.size(), eof.begin());

  EXPECT_FALSE(assembler.Feed(packets.front().data(), packets.front().size(), 1000));
  EXPECT_THROW(assembler.Feed(eof.data(), eof.size(), 1001), std::runtime_error);
  for (std::size_t i = 0; i + 1 < packets.size(); ++i) {
    EXPECT_FALSE(assembler.Feed(packets[i].data(), packets[i].size(), 2000 + i));
  }
  const auto frame = assembler.Feed(eof.data(), eof.size(), 2100);
  ASSERT_TRUE(frame);
  EXPECT_EQ(frame->first_payload_host_ns, 2000);
  EXPECT_EQ(frame->metadata_size, 2048U);
  EXPECT_EQ(frame->image, (std::vector<uint8_t>{1, 2, 3, 4, 5, 6, 7, 8, 9}));
}

TEST(VendorPayload, ExtendedFragmentsRejectMissingTailAndExtraExtensions)
{
  camera::VendorPayloadAssembler assembler;
  const auto packets = ExtendedPayloads();
  for (unsigned i = 0; i < 8; ++i) {
    EXPECT_FALSE(assembler.Feed(packets[i].data(), packets[i].size(), 1));
  }
  EXPECT_THROW(assembler.Feed(packets.back().data(), packets.back().size(), 1), std::runtime_error);
  for (unsigned i = 0; i < 9; ++i) {
    EXPECT_FALSE(assembler.Feed(packets[i].data(), packets[i].size(), 2));
  }
  EXPECT_THROW(assembler.Feed(packets[0].data(), packets[0].size(), 2), std::runtime_error);
  EXPECT_THROW(assembler.Feed(packets[8].data(), packets[8].size(), 2), std::runtime_error);
}

TEST(VendorPayload, ReassemblesFiveExtensionsAndImageWithOriginalArrivalTime)
{
  camera::VendorPayloadAssembler assembler;
  auto payloads = Payloads(kHeader + kRow);
  std::optional<camera::UsbStereoFrame> frame;
  for (std::size_t i = 0; i < payloads.size(); ++i) {
    frame = assembler.Feed(payloads[i].data(), payloads[i].size(), 1000 + i);
    EXPECT_EQ(frame.has_value(), i == payloads.size() - 1);
  }
  ASSERT_TRUE(frame);
  EXPECT_EQ(frame->first_payload_host_ns, 1000);
  EXPECT_EQ(frame->image, (std::vector<uint8_t>{1, 2, 3, 4, 5}));
  EXPECT_EQ(camera::ParseVendorMetadata(frame->metadata.data(), 1024).frame_id, 1024U);
}

TEST(VendorPayload, MissingExtensionDoesNotProducePartialOrMispairedMetadata)
{
  camera::VendorPayloadAssembler assembler;
  auto payloads = Payloads(kHeader + kRow);
  for (unsigned i = 0; i < 3; ++i) {
    EXPECT_FALSE(assembler.Feed(payloads[i].data(), payloads[i].size(), 1000));
  }
  EXPECT_THROW(assembler.Feed(payloads[4].data(), payloads[4].size(), 1000), std::runtime_error);
  std::optional<camera::UsbStereoFrame> frame;
  for (const auto & payload : payloads) {
    frame = assembler.Feed(payload.data(), payload.size(), 2000);
  }
  ASSERT_TRUE(frame);
  EXPECT_EQ(frame->image.size(), 5U);
}

TEST(VendorPayload, OptionalMetadataAcceptsStandardUvcAndPreservesPixels)
{
  auto packets = Payloads(kHeader + kRow);
  for (auto & packet : packets) {
    packet.erase(packet.begin() + 12, packet.begin() + packet[0]);
    packet[0] = 12;
  }
  camera::VendorPayloadAssembler strict;
  EXPECT_THROW(strict.Feed(packets.front().data(), packets.front().size(), 1), std::runtime_error);
  camera::VendorPayloadAssembler optional(camera::kMaxUsbImageBytes, true);
  std::optional<camera::UsbStereoFrame> frame;
  for (std::size_t i = 0; i < packets.size(); ++i) {
    frame = optional.Feed(packets[i].data(), packets[i].size(), 1000 + i);
    EXPECT_EQ(frame.has_value(), i == packets.size() - 1);
  }
  ASSERT_TRUE(frame);
  EXPECT_EQ(frame->first_payload_host_ns, 1000);
  EXPECT_EQ(frame->metadata_size, 0U);
  EXPECT_EQ(frame->image, (std::vector<uint8_t>{1, 2, 3, 4, 5}));
}

TEST(VendorPayload, OptionalMetadataDoesNotAcceptTailOfPartiallyExtendedFrame)
{
  camera::VendorPayloadAssembler assembler(camera::kMaxUsbImageBytes, true);
  const auto extended = Payloads(kHeader + kRow, 1);
  auto plain = extended;
  for (auto & packet : plain) {
    packet.erase(packet.begin() + 12, packet.begin() + packet[0]);
    packet[0] = 12;
  }
  EXPECT_FALSE(assembler.Feed(extended[0].data(), extended[0].size(), 1000));
  EXPECT_THROW(assembler.Feed(plain[1].data(), plain[1].size(), 1001), std::runtime_error);
  auto error_packet = plain[2];
  error_packet[1] |= 0x40;
  EXPECT_THROW(assembler.Feed(error_packet.data(), error_packet.size(), 1002), std::runtime_error);
  for (std::size_t i = 2; i < plain.size(); ++i) {
    EXPECT_FALSE(assembler.Feed(plain[i].data(), plain[i].size(), 1000 + i));
  }
  auto next = Payloads(kHeader + kRow, 2);
  std::optional<camera::UsbStereoFrame> frame;
  for (const auto & packet : next) {
    frame = assembler.Feed(packet.data(), packet.size(), 2000);
  }
  ASSERT_TRUE(frame);
  EXPECT_EQ(frame->metadata_size, 1024U);
  EXPECT_EQ(frame->image, (std::vector<uint8_t>{1, 2, 3, 4, 5}));
}

TEST(VendorPayload, NewUvcPtsDiscardsUnfinishedImage)
{
  camera::VendorPayloadAssembler assembler;
  auto first = Payloads(kHeader + kRow, 1);
  auto second = Payloads(kHeader + kRow, 2);
  assembler.Feed(first[0].data(), first[0].size(), 1000);
  std::optional<camera::UsbStereoFrame> frame;
  for (const auto & payload : second) {
    frame = assembler.Feed(payload.data(), payload.size(), 2000);
  }
  ASSERT_TRUE(frame);
  EXPECT_EQ(frame->first_payload_host_ns, 2000);
  EXPECT_EQ(frame->image.size(), 5U);
  EXPECT_EQ(assembler.IncompleteFrameCount(), 1U);
  assembler.Reset();
  EXPECT_EQ(assembler.IncompleteFrameCount(), 1U);
  for (const auto & payload : second) {
    assembler.Feed(payload.data(), payload.size(), 3000);
  }
  EXPECT_EQ(assembler.IncompleteFrameCount(), 1U);
}

TEST(VendorPayload, RejectsDeviceErrorsBadHeadersAndUnboundedImages)
{
  camera::VendorPayloadAssembler assembler(1);
  auto payloads = Payloads(kHeader + kRow);
  assembler.Feed(payloads[0].data(), payloads[0].size(), 1000);
  EXPECT_THROW(assembler.Feed(payloads[1].data(), payloads[1].size(), 1000), std::runtime_error);
  payloads[0][1] |= 0x40;
  EXPECT_THROW(assembler.Feed(payloads[0].data(), payloads[0].size(), 1000), std::runtime_error);
  payloads[0][0] = 1;
  EXPECT_THROW(assembler.Feed(payloads[0].data(), payloads[0].size(), 1000), std::runtime_error);
}

TEST(VendorTimeline, RejectsObservedFrameRegressionWithoutAdvancingWatermarks)
{
  camera::VendorTimeline timeline;
  timeline.check_imu = true;
  timeline.stop_on_imu_gap = false;
  EXPECT_TRUE(timeline.Check(Frame(23, 2356221652)).accepted);
  EXPECT_FALSE(timeline.Check(Frame(31, 2355983334)).accepted);
  EXPECT_TRUE(timeline.Check(Frame(32, 2356521551)).accepted);
}

TEST(VendorTimeline, IndependentlyRejectsImuRegressionAndZeroExposure)
{
  camera::VendorTimeline timeline;
  timeline.check_imu = true;
  EXPECT_TRUE(timeline.Check(Frame(1, 1000000)).accepted);
  auto frame = Frame(2, 1003333);
  frame.samples[0].timestamp_us = 1000500;
  EXPECT_FALSE(timeline.Check(frame).accepted);
  frame = Frame(2, 1003333);
  frame.exposure_us = 0;
  EXPECT_FALSE(timeline.Check(frame).accepted);
  EXPECT_TRUE(timeline.Check(Frame(2, 1003333)).accepted);
}

TEST(VendorTimeline, ChecksEntireBatchBeforeUpdatingAnyImuWatermark)
{
  camera::VendorTimeline timeline;
  timeline.check_imu = true;
  auto first = Frame(1, 1000000);
  first.samples.push_back(first.samples.front());
  first.samples.back().temperature = 1;
  EXPECT_FALSE(timeline.Check(first).accepted);
  EXPECT_TRUE(timeline.Check(Frame(1, 1000000)).accepted);
}

TEST(VendorTimeline, ExactBoundaryRepeatKeepsRemainingSamplesWithoutAGap)
{
  camera::VendorTimeline timeline;
  timeline.check_imu = true;
  auto first = Frame(1, 1000000);
  first.samples.front().gyro = {2, -1, 0};
  first.samples.front().accel = {-245, -56, 999};
  first.samples.front().temperature = 2032;
  ASSERT_TRUE(timeline.Check(first).accepted);
  auto next = Frame(2, 1003333);
  next.samples.insert(next.samples.begin(), first.samples.back());
  const auto result = timeline.Check(next);
  ASSERT_TRUE(result.accepted);
  EXPECT_TRUE(result.imu_duplicate_mask[0]);
  EXPECT_FALSE(result.imu_duplicate_mask[1]);
  EXPECT_EQ(result.imu_duplicate_samples, 1U);
  EXPECT_FALSE(result.imu_gap);
  EXPECT_EQ(result.missing_frames, 0U);
  EXPECT_TRUE(timeline.Check(Frame(3, 1006666)).accepted);
  timeline.Reset();
  EXPECT_EQ(timeline.Check(first).imu_duplicate_samples, 0U);
}

TEST(VendorTimeline, ExactRepeatsWithinBatchOrEntirelyRepeatedBatchKeepImage)
{
  camera::VendorTimeline timeline;
  timeline.check_imu = true;
  auto frame = Frame(1, 1000000);
  frame.samples.push_back(frame.samples.front());
  auto result = timeline.Check(frame);
  ASSERT_TRUE(result.accepted);
  EXPECT_FALSE(result.imu_duplicate_mask[0]);
  EXPECT_TRUE(result.imu_duplicate_mask[1]);
  frame.frame_id = 2;
  frame.timestamp_us += 3333;
  result = timeline.Check(frame);
  EXPECT_TRUE(result.accepted);
  EXPECT_EQ(result.imu_duplicate_samples, 2U);
  EXPECT_FALSE(result.imu_gap);
  EXPECT_TRUE(timeline.Check(Frame(3, 1006666)).accepted);
}

TEST(VendorTimeline, SameTimestampWithDifferentValuesStillRejectsWithoutCommitting)
{
  for (unsigned field = 0; field < 7; ++field) {
    camera::VendorTimeline timeline;
    timeline.check_imu = true;
    const auto first = Frame(1, 1000000);
    ASSERT_TRUE(timeline.Check(first).accepted);
    auto next = Frame(2, 1003333);
    next.samples.insert(next.samples.begin(), first.samples.back());
    if (field < 3) {next.samples[0].gyro[field] = 1;} else if (field < 6) {
      next.samples[0].accel[field - 3] = 1;
    } else {next.samples[0].temperature = 1;}
    EXPECT_FALSE(timeline.Check(next).accepted);
    EXPECT_TRUE(timeline.Check(Frame(2, 1003333)).accepted);
  }
}

TEST(VendorTimeline, DuplicateBeforeRealGapDoesNotBypassGapProtection)
{
  camera::VendorTimeline timeline;
  timeline.check_imu = true;
  auto first = Frame(1, 1000000);
  ASSERT_TRUE(timeline.Check(first).accepted);
  auto next = Frame(2, 1030000);
  next.samples.insert(next.samples.begin(), first.samples.back());
  const auto result = timeline.Check(next);
  EXPECT_FALSE(result.accepted);
  EXPECT_TRUE(result.imu_gap);
  EXPECT_TRUE(timeline.IsFaulted());
}

TEST(VendorTimeline, ImuGapLatchesUntilExplicitReset)
{
  camera::VendorTimeline timeline;
  timeline.check_imu = true;
  ASSERT_TRUE(timeline.Check(Frame(1, 1000000)).accepted);
  auto result = timeline.Check(Frame(2, 1100000));
  EXPECT_FALSE(result.accepted);
  EXPECT_TRUE(result.imu_gap);
  EXPECT_FALSE(timeline.Check(Frame(3, 1103333)).accepted);
  timeline.Reset();
  EXPECT_TRUE(timeline.check_imu);
  EXPECT_TRUE(timeline.Check(Frame(3, 1103333)).accepted);
}

TEST(VendorTimeline, DebugContinuationReportsGapWithoutInventingSamples)
{
  camera::VendorTimeline timeline;
  timeline.check_imu = true;
  timeline.stop_on_imu_gap = false;
  ASSERT_TRUE(timeline.Check(Frame(1, 1000000)).accepted);
  const auto result = timeline.Check(Frame(11, 1266640));
  EXPECT_TRUE(result.accepted);
  EXPECT_TRUE(result.imu_gap);
  EXPECT_EQ(result.missing_frames, 9U);
}

TEST(VendorTimeline, RejectsMissingAndOutOfWindowImuAndHandlesDisconnectLatch)
{
  camera::VendorTimeline timeline;
  timeline.check_imu = true;
  auto frame = Frame(1, 1000000);
  frame.samples.clear();
  EXPECT_FALSE(timeline.Check(frame).accepted);
  frame = Frame(1, 1000000);
  frame.samples[0].timestamp_us += 200000;
  EXPECT_FALSE(timeline.Check(frame).accepted);
  timeline.LatchFault("USB disconnected");
  EXPECT_FALSE(timeline.Check(Frame(1, 1000000)).accepted);
}

TEST(DeviceClock, SharesOneFixedMappingWithoutClampingDeviceTime)
{
  camera::DeviceClockMapper mapper;
  EXPECT_THROW(mapper.Map(1000), std::runtime_error);
  mapper.Anchor(2000000, 10000000000LL);
  EXPECT_EQ(mapper.Map(1990000), 9990000000LL);
  EXPECT_EQ(mapper.Map(2003333) - mapper.Map(2000000), 3333000);
  EXPECT_LT(mapper.Map(1990000), mapper.Map(2000000));
  EXPECT_THROW(mapper.Map(-1), std::runtime_error);
  EXPECT_THROW(mapper.Anchor(0, 1000), std::runtime_error);
}

TEST(ImuConversion, UsesConfiguredSensitivityAndSiUnitsWithoutAxisRemapping)
{
  camera::RawImuSample raw;
  raw.gyro = {{100, -100, 0}};
  raw.accel = {{1000, 0, -1000}};
  const auto si = camera::ConvertImuToSi(raw, 100.0, 1000.0);
  EXPECT_DOUBLE_EQ(si.angular_velocity[0], 0.017453292519943295);
  EXPECT_DOUBLE_EQ(si.angular_velocity[1], -0.017453292519943295);
  EXPECT_DOUBLE_EQ(si.linear_acceleration[0], 9.80665);
  EXPECT_DOUBLE_EQ(si.linear_acceleration[2], -9.80665);
  EXPECT_THROW(camera::ConvertImuToSi(raw, 0.0, 1000.0), std::invalid_argument);
  EXPECT_THROW(camera::ConvertImuToSi(raw, 100.0, -1.0), std::invalid_argument);
  EXPECT_THROW(camera::ConvertImuToSi(raw, 1e-320, 1e-320), std::invalid_argument);
}
