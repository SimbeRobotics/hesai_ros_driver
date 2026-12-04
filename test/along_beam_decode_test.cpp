/************************************************************************************************
  Copyright (C) 2026 Simbe Robotics, Inc.
  All rights reserved.

  JT128 decoding along each beam (no atan2 / asin per point) against the SDK's angle round trip, with and without range offsets.
************************************************************************************************/
#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <memory>
#include <random>
#include <vector>

#include "udp1_4_parser.h"

using namespace hesai::lidar;

namespace
{

constexpr int kLasers = 128;
constexpr int kBlocks = 2;
constexpr uint8_t kDistanceUnitMm = 4;

std::vector<uint8_t> Jt128Packet(uint16_t azimuth, const std::vector<uint16_t>& distances)
{
  HS_LIDAR_HEADER_ME_V4 header{};
  header.m_u8LaserNum = kLasers;
  header.m_u8BlockNum = kBlocks;
  header.m_u8DistUnit = kDistanceUnitMm;
  std::vector<uint8_t> packet(header.packetSize(), 0);
  const uint8_t pre_header[] = {0xEE, 0xFF, 1, 4, 137, 0};
  std::memcpy(packet.data(), pre_header, sizeof(pre_header));
  std::memcpy(packet.data() + sizeof(HS_LIDAR_PRE_HEADER), &header, sizeof(header));
  uint8_t* body = packet.data() + sizeof(HS_LIDAR_PRE_HEADER) + sizeof(HS_LIDAR_HEADER_ME_V4);
  for (int block = 0; block < kBlocks; ++block) {
    const uint16_t block_azimuth = azimuth + block * 10;
    std::memcpy(body, &block_azimuth, sizeof(block_azimuth));
    body += sizeof(HS_LIDAR_BODY_AZIMUTH_ME_V4);
    for (int laser = 0; laser < kLasers; ++laser) {
      const uint16_t distance = distances[block * kLasers + laser];
      std::memcpy(body, &distance, sizeof(distance));
      body[2] = static_cast<uint8_t>(laser);
      body += header.unitSize();
    }
  }
  return packet;
}

class AlongBeamDecodeTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    parser_ = std::make_unique<Udp1_4Parser<LidarPointXYZIRT>>(STR_OTHER);
    parser_->LoadCorrectionFile(JT128_CORRECTION_FILE);
    ASSERT_TRUE(parser_->isSetCorrectionSucc());
    std::mt19937 random(7);
    std::uniform_int_distribution<int> distance(0, 15000);
    std::vector<uint16_t> distances(kLasers * kBlocks);
    for (size_t i = 0; i < distances.size(); ++i) {
      // Some no-returns and some too close to be corrected among the ranges
      distances[i] = (i % 17 == 0) ? 0 : (i % 23 == 0) ? 10 : static_cast<uint16_t>(distance(random));
    }
    const std::vector<uint8_t> bytes = Jt128Packet(12345, distances);
    frame_.fParam.distance_correction_flag = true;
    ASSERT_EQ(parser_->DecodePacket(frame_, UdpPacket(bytes.data(), static_cast<uint16_t>(bytes.size()))), 0);
    ASSERT_EQ(frame_.packet_num, 1u);
  }

  std::vector<LidarPointXYZIRT> Decode()
  {
    parser_->ComputeXYZI(frame_, 0);
    return std::vector<LidarPointXYZIRT>(frame_.points, frame_.points + frame_.valid_points[0]);
  }

  // A FOV filter that keeps everything still needs the corrected angles, so the SDK takes its angle round trip
  std::vector<LidarPointXYZIRT> DecodeThroughAngles()
  {
    frame_.fParam.config.fov_start = 0;
    frame_.fParam.config.fov_end = 360;
    std::vector<LidarPointXYZIRT> points = Decode();
    frame_.fParam.config.fov_start = -1;
    frame_.fParam.config.fov_end = -1;
    return points;
  }

  static void ExpectSamePoints(const std::vector<LidarPointXYZIRT>& expected, const std::vector<LidarPointXYZIRT>& actual)
  {
    ASSERT_EQ(expected.size(), actual.size());
    for (size_t i = 0; i < expected.size(); ++i) {
      // The angle round trip truncates to 1/25600 deg, ~1e-6 rad: 0.1 mm out at 60 m
      EXPECT_NEAR(expected[i].x, actual[i].x, 1e-4) << i;
      EXPECT_NEAR(expected[i].y, actual[i].y, 1e-4) << i;
      EXPECT_NEAR(expected[i].z, actual[i].z, 1e-4) << i;
      EXPECT_EQ(expected[i].ring, actual[i].ring);
      EXPECT_EQ(expected[i].intensity, actual[i].intensity);
    }
  }

  std::unique_ptr<Udp1_4Parser<LidarPointXYZIRT>> parser_;
  LidarDecodedFrame<LidarPointXYZIRT> frame_{4, kLasers * kBlocks};
};

TEST_F(AlongBeamDecodeTest, PlacesPointsWhereTheAngleRoundTripDoes)
{
  const std::vector<LidarPointXYZIRT> along_beam = Decode();
  ASSERT_EQ(along_beam.size(), static_cast<size_t>(kLasers * kBlocks));
  ExpectSamePoints(DecodeThroughAngles(), along_beam);
}

TEST_F(AlongBeamDecodeTest, TakesRangeOffsetsOffAlongEachBeamOnBothPaths)
{
  const std::vector<LidarPointXYZIRT> uncorrected = Decode();
  constexpr int kChannel = 5;
  constexpr float kOffset = 0.02f;
  frame_.fParam.range_offsets.assign(kLasers, 0.0f);
  frame_.fParam.range_offsets[kChannel] = kOffset;
  const std::vector<LidarPointXYZIRT> corrected = Decode();
  ExpectSamePoints(DecodeThroughAngles(), corrected);

  int moved = 0;
  for (size_t i = 0; i < corrected.size(); ++i) {
    const float shift = std::hypot(corrected[i].x - uncorrected[i].x, corrected[i].y - uncorrected[i].y, corrected[i].z - uncorrected[i].z);
    const float range = std::hypot(uncorrected[i].x, uncorrected[i].y, uncorrected[i].z);
    if (corrected[i].ring == kChannel && range > 0.2f) {
      EXPECT_NEAR(shift, kOffset, 1e-5) << i;
      EXPECT_LT(std::hypot(corrected[i].x, corrected[i].y, corrected[i].z), range);
      ++moved;
    } else if (corrected[i].ring != kChannel) {
      EXPECT_FLOAT_EQ(shift, 0.0f) << i;
    }
  }
  EXPECT_GT(moved, 0);
}

TEST_F(AlongBeamDecodeTest, LeavesNoReturnsAtTheOrigin)
{
  for (const LidarPointXYZIRT& point : Decode()) {
    if (std::hypot(point.x, point.y, point.z) < 0.01f) {
      EXPECT_FLOAT_EQ(point.x, 0.0f);
      EXPECT_FLOAT_EQ(point.y, 0.0f);
      EXPECT_FLOAT_EQ(point.z, 0.0f);
    }
  }
}

}  // namespace
