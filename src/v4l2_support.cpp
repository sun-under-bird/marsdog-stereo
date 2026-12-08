// Copyright 2026 MarsDogPlatform contributors
// SPDX-License-Identifier: Apache-2.0
#include "stereo_v4l2_camera/v4l2_support.hpp"
#include <fcntl.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

namespace stereo_v4l2_camera
{
int V4l2Api::Open(const std::string & path) {return open(path.c_str(), O_RDWR | O_NONBLOCK);}
int V4l2Api::Ioctl(int fd, unsigned long request, void * argument)
{return ioctl(fd, request, argument);}
int V4l2Api::Poll(pollfd * descriptor, int timeout_ms) {return poll(descriptor, 1, timeout_ms);}
void * V4l2Api::Map(int fd, std::size_t length, uint32_t offset)
{return mmap(nullptr, length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, offset);}
int V4l2Api::Unmap(void * address, std::size_t length) {return munmap(address, length);}
int V4l2Api::Close(int fd) {return close(fd);}
}  // namespace stereo_v4l2_camera
