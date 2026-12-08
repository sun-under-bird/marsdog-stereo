// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
// Explicit hardware collector. Used by scripts/u2sc132_overnight.py, never by tests.
#include "stereo_v4l2_camera/usb_camera.hpp"
#include "stereo_v4l2_camera/vendor_metadata.hpp"

#include <opencv2/imgcodecs.hpp>

#include <chrono>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <thread>

namespace
{
volatile std::sig_atomic_t stopped = 0;
void Stop(int) {stopped = 1;}
int64_t HostNs()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
}
std::string Quote(const std::string & value)
{
  std::ostringstream out;
  out << '"';
  for (unsigned char c : value) {
    if (c == '"' || c == '\\') {out << '\\' << c;} else if (c < 32) {
      out << "\\u" << std::hex << std::setw(4) << std::setfill('0') << unsigned(c) << std::dec;
    } else {out << c;}
  }
  out << '"';
  return out.str();
}
void WriteLe(std::ostream & out, uint64_t value, unsigned count)
{
  for (unsigned i = 0; i < count; ++i) {
    out.put(static_cast<char>((value >> (8 * i)) & 255));
  }
}
}  // namespace

int main(int argc, char ** argv)
{
  std::signal(SIGINT, Stop);
  std::signal(SIGTERM, Stop);
  try {
    if (argc < 4 || argc > 6) {
      throw std::runtime_error(
              "usage: u2sc132_soak MJPEG|YUYV seconds output_directory "
              "[--include-vendor-text] [--stop-on-usb-error]");
    }
    bool include_vendor_text = false, stop_on_usb_error = false;
    for (int i = 4; i < argc; ++i) {
      if (std::string(argv[i]) == "--include-vendor-text") {
        include_vendor_text = true;
      } else if (std::string(argv[i]) == "--stop-on-usb-error") {stop_on_usb_error = true;} else {
        throw std::invalid_argument("unknown collector option");
      }
    }
    const std::string format = argv[1];
    const int duration = std::stoi(argv[2]);
    if ((format != "MJPEG" && format != "YUYV") || duration < 1 || duration > 604800) {
      throw std::runtime_error("invalid format or duration (1..604800 seconds)");
    }
    const std::filesystem::path directory(argv[3]);
    // A fresh directory is prepared by the supervisor; never truncate an old capture.
    if (std::filesystem::exists(directory / "vendor_blocks.bin")) {
      throw std::runtime_error("capture output already exists");
    }
    std::ofstream blocks(directory / "vendor_blocks.bin", std::ios::binary);
    std::ofstream headers(directory / "uvc_headers.bin", std::ios::binary);
    blocks.exceptions(std::ios::badbit | std::ios::failbit);
    headers.exceptions(std::ios::badbit | std::ios::failbit);
    headers.write("UCH2", 4);
    // Per payload: little endian uint32 session, uint64 host_ns, uint32 payload_size,
    // uint8 saved_header_length, then original header bytes. No full video is logged.
    stereo_v4l2_camera::UsbCameraConfig config;
    config.mjpeg = format == "MJPEG";
    stereo_v4l2_camera::UsbCamera camera;
    stereo_v4l2_camera::VendorPayloadAssembler assembler;
    const auto begin = std::chrono::steady_clock::now();
    auto last_frame = begin;
    auto last_flush = begin;
    bool opened = false;
    bool pending_frame = false;
    uint32_t pending_pts = 0;
    unsigned session = 0, bad_images = 0;
    uint64_t index = 0, block_offset = 0;
    std::cout << "{\"type\":\"started\",\"host_ns\":" << HostNs() << "}" << std::endl;
    while (!stopped && std::chrono::steady_clock::now() - begin < std::chrono::seconds(duration)) {
      if (!opened) {
        try {
          camera.Open(config);
          opened = true;
          ++session;
          assembler.Reset();
          pending_frame = false;
          last_frame = std::chrono::steady_clock::now();
          std::cout << "{\"type\":\"session_open\",\"session\":" << session << "}" << std::endl;
        } catch (const std::exception & error) {
          std::cout << "{\"type\":\"open_error\",\"message\":" << Quote(error.what()) << "}" <<
            std::endl;
          if (stop_on_usb_error) {throw;}
          std::this_thread::sleep_for(std::chrono::seconds(1));
          continue;
        }
      }
      const std::vector<uint8_t> * buffer = nullptr;
      try {
        buffer = &camera.ReadPayload();
      } catch (const std::exception & error) {
        std::cout << "{\"type\":\"transport_error\",\"session\":" << session <<
          ",\"message\":" << Quote(error.what()) << "}" << std::endl;
        if (stop_on_usb_error) {throw;}
        camera.Close(); opened = false; continue;
      }
      const auto host_ns = camera.LastPayloadHostNs();
      const auto now = std::chrono::steady_clock::now();
      if (now - last_frame > std::chrono::seconds(15)) {
        std::cout << "{\"type\":\"no_frame_timeout\",\"session\":" << session << "}" << std::endl;
        if (stop_on_usb_error) {throw std::runtime_error("no frame: automatic reconnect disabled");}
        camera.Close(); opened = false; continue;
      }
      if (buffer->empty()) {continue;}
      const auto & payload = *buffer;
      const uint8_t length = payload[0] <= payload.size() ? payload[0] : 0;
      WriteLe(headers, session, 4); WriteLe(headers, host_ns, 8);
      WriteLe(headers, payload.size(), 4); headers.put(static_cast<char>(length));
      headers.write(reinterpret_cast<const char *>(payload.data()), length);
      if (payload.size() >= 12) {
        uint32_t pts = 0;
        for (unsigned i = 0; i < 4; ++i) {
          pts |= uint32_t(payload[2 + i]) << (8 * i);
        }
        if (pending_frame && pending_pts != pts) {
          std::cout << "{\"type\":\"incomplete_frame\",\"session\":" << session << "}" << std::endl;
        }
        pending_pts = pts;
        pending_frame = (payload[1] & 2) == 0;
      }
      std::optional<stereo_v4l2_camera::UsbStereoFrame> frame;
      try {
        frame = assembler.Feed(payload.data(), payload.size(), host_ns);
      } catch (const std::exception & error) {
        pending_frame = false;
        std::cout << "{\"type\":\"assembly_error\",\"session\":" << session <<
          ",\"message\":" << Quote(error.what()) << "}" << std::endl;
      }
      if (frame) {
        last_frame = now;
        const uint64_t current_index = index++;
        blocks.write(
          reinterpret_cast<const char *>(frame->metadata.data()),
          frame->metadata_size);
        uint32_t uvc_pts = 0;
        for (unsigned i = 0; i < 4; ++i) {
          uvc_pts |= uint32_t(payload[2 + i]) << (8 * i);
        }
        std::cout << "{\"type\":\"frame\",\"index\":" << current_index << ",\"session\":" <<
          session <<
          ",\"first_payload_host_ns\":" << frame->first_payload_host_ns <<
          ",\"completion_host_ns\":" << host_ns <<
          ",\"elapsed_s\":" << std::chrono::duration<double>(now - begin).count() <<
          ",\"uvc_pts_raw\":" << uvc_pts << ",\"image_bytes\":" << frame->image.size() <<
          ",\"vendor_block_offset\":" << block_offset <<
          ",\"vendor_block_bytes\":" << frame->metadata_size;
        block_offset += frame->metadata_size;
        try {
          const auto metadata = stereo_v4l2_camera::ParseVendorMetadata(
            frame->metadata.data(), frame->metadata_size);
          std::cout << ",\"parse_ok\":true,\"fid\":" << metadata.frame_id <<
            ",\"pts_us\":" << metadata.timestamp_us << ",\"exposure_us\":" <<
            metadata.exposure_us <<
            ",\"imu_timestamps_us\":[";
          for (std::size_t i = 0; i < metadata.samples.size(); ++i) {
            if (i) {std::cout << ',';}
            std::cout << metadata.samples[i].timestamp_us;
          }
          std::cout << ']';
          if (include_vendor_text) {
            std::cout << ",\"vendor_text\":" << Quote(metadata.text);
          }
        } catch (const std::exception & error) {
          std::cout << ",\"parse_ok\":false,\"parse_error\":" << Quote(error.what());
          if (include_vendor_text) {
            std::ostringstream hex;
            for (std::size_t i = 0; i < frame->metadata_size; ++i) {
              const auto byte = frame->metadata[i];
              hex << std::hex << std::setw(2) << std::setfill('0') << unsigned(byte);
            }
            std::cout << ",\"vendor_block_hex\":" << Quote(hex.str());
          }
        }
        bool decode_ok = false;
        std::string image_error;
        try {
          if (config.mjpeg) {
            const auto image = cv::imdecode(frame->image, cv::IMREAD_GRAYSCALE);
            decode_ok = !image.empty() && image.cols == config.width && image.rows == config.height;
            if (decode_ok && current_index % 30 == 0) {
              cv::Scalar mean, deviation;
              cv::meanStdDev(image, mean, deviation);
              std::cout << ",\"image_mean\":" << mean[0] << ",\"image_stddev\":" << deviation[0];
            }
          } else {
            decode_ok = frame->image.size() ==
              static_cast<std::size_t>(config.width) * config.height * 2;
          }
        } catch (const std::exception & error) {
          image_error = error.what();
        }
        uint64_t hash = 14695981039346656037ULL;
        for (uint8_t byte : frame->image) {
          hash = (hash ^ byte) * 1099511628211ULL;
        }
        std::cout << ",\"image_hash\":" << hash << ",\"decode_ok\":" <<
          (decode_ok ? "true" : "false") <<
          ",\"image_error\":" << Quote(image_error) << "}" << std::endl;
        if (!decode_ok && bad_images < 10) {
          std::filesystem::create_directories(directory / "bad_images");
          std::ofstream bad(directory / "bad_images" / (std::to_string(current_index) + ".bin"),
            std::ios::binary);
          bad.write(reinterpret_cast<const char *>(frame->image.data()), frame->image.size());
          ++bad_images;
        }
      }
      if (now - last_flush >= std::chrono::seconds(10)) {
        blocks.flush(); headers.flush(); last_flush = now;
      }
    }
    camera.Close(); blocks.flush(); headers.flush();
    if (camera.CloseError() < 0) {
      throw std::runtime_error("USB stream stop/release failed; inspect device before restarting");
    }
    std::cout << "{\"type\":\"finished\",\"interrupted\":" << (stopped ? "true" : "false") <<
      ",\"frames\":" << index << "}" << std::endl;
    return 0;
  } catch (const std::exception & error) {
    std::cerr << error.what() << std::endl;
    return 1;
  }
}
