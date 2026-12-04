/************************************************************************************************
  Copyright (C) 2026 Simbe Robotics, Inc.
  All rights reserved.

  SocketSource hands out batched (recvmmsg) and GRO-coalesced datagrams one at a time, in order, as single recvfrom calls did.
************************************************************************************************/
#include <gtest/gtest.h>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/udp.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstring>
#include <memory>
#include <thread>
#include <vector>

#include "socket_source.h"

#ifndef UDP_SEGMENT
#define UDP_SEGMENT 103
#endif

using namespace hesai::lidar;

namespace
{

uint16_t FreeUdpPort()
{
  const int sock = socket(AF_INET, SOCK_DGRAM, 0);
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  bind(sock, reinterpret_cast<sockaddr*>(&address), sizeof(address));
  socklen_t length = sizeof(address);
  getsockname(sock, reinterpret_cast<sockaddr*>(&address), &length);
  close(sock);
  return ntohs(address.sin_port);
}

class SocketSourceTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    port_ = FreeUdpPort();
    source_ = std::make_unique<SocketSource>(port_, "127.0.0.1");
    ASSERT_TRUE(source_->Open());
    sender_ = socket(AF_INET, SOCK_DGRAM, 0);
    destination_.sin_family = AF_INET;
    destination_.sin_port = htons(port_);
    destination_.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  }

  void TearDown() override { close(sender_); }

  // Every datagram Receive hands out until count of them came or a second passed
  std::vector<std::vector<uint8_t>> ReceiveDatagrams(size_t count)
  {
    std::vector<std::vector<uint8_t>> datagrams;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (datagrams.size() < count && std::chrono::steady_clock::now() < deadline) {
      UdpPacket packet;
      const int length = source_->Receive(packet, kBufSize);
      if (length > 0) {
        datagrams.emplace_back(packet.buffer, packet.buffer + length);
        EXPECT_EQ(packet.ip, htonl(INADDR_LOOPBACK));
      } else if (length < 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
    }
    return datagrams;
  }

  static std::vector<uint8_t> Pattern(size_t length, uint8_t seed)
  {
    std::vector<uint8_t> bytes(length);
    for (size_t i = 0; i < length; ++i) bytes[i] = static_cast<uint8_t>(seed + i * 7);
    return bytes;
  }

  uint16_t port_ = 0;
  std::unique_ptr<SocketSource> source_;
  int sender_ = -1;
  sockaddr_in destination_{};
};

TEST_F(SocketSourceTest, HandsOutQueuedDatagramsOneByOneInOrder)
{
  constexpr int kCount = 100;
  for (int i = 0; i < kCount; ++i) {
    const std::vector<uint8_t> bytes = Pattern(100 + i, static_cast<uint8_t>(i));
    ASSERT_EQ(sendto(sender_, bytes.data(), bytes.size(), 0, reinterpret_cast<sockaddr*>(&destination_), sizeof(destination_)),
              static_cast<ssize_t>(bytes.size()));
  }
  const std::vector<std::vector<uint8_t>> datagrams = ReceiveDatagrams(kCount);
  ASSERT_EQ(datagrams.size(), static_cast<size_t>(kCount));
  for (int i = 0; i < kCount; ++i) EXPECT_EQ(datagrams[i], Pattern(100 + i, static_cast<uint8_t>(i))) << i;
}

TEST_F(SocketSourceTest, SplitsASegmentedSendBackIntoItsDatagrams)
{
  constexpr size_t kSegment = 1000;
  const std::vector<uint8_t> bytes = Pattern(5 * kSegment + 300, 3);
  const int segment = kSegment;
  if (setsockopt(sender_, SOL_UDP, UDP_SEGMENT, &segment, sizeof(segment)) != 0) GTEST_SKIP() << "no UDP GSO on this kernel";
  ASSERT_EQ(sendto(sender_, bytes.data(), bytes.size(), 0, reinterpret_cast<sockaddr*>(&destination_), sizeof(destination_)),
            static_cast<ssize_t>(bytes.size()));
  const std::vector<std::vector<uint8_t>> datagrams = ReceiveDatagrams(6);
  ASSERT_EQ(datagrams.size(), 6u);
  for (size_t i = 0; i < datagrams.size(); ++i) {
    const size_t start = i * kSegment;
    const size_t length = std::min(kSegment, bytes.size() - start);
    EXPECT_EQ(datagrams[i], std::vector<uint8_t>(bytes.begin() + start, bytes.begin() + start + length)) << i;
  }
}

TEST_F(SocketSourceTest, ReportsATimeoutWhenNothingArrives)
{
  UdpPacket packet;
  EXPECT_EQ(source_->Receive(packet, kBufSize), -1);
  EXPECT_EQ(source_->Receive(packet, kBufSize), 0);
  EXPECT_TRUE(packet.is_timeout);
}

}  // namespace
