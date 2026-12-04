/************************************************************************************************
  Copyright (C) 2026 Simbe Robotics, Inc.
  All rights reserved.

  The published point layout, and the clouds SendPointCloud makes from decoded frames: whole rotations and slices, deskewed to
  their ends from the lidar's gyro, with point times relative to the stamps.
************************************************************************************************/
#include <gtest/gtest.h>

#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <chrono>
#include <cmath>
#include <algorithm>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

#include "source_driver_ros2.hpp"

namespace
{

using sensor_msgs::msg::PointCloud2;
using hesai_ros_driver::CloudPoint;

constexpr double kScanStart = 1000.0;
constexpr double kRotationSeconds = 0.1;
constexpr int kPointsPerSlice = 500;
constexpr double kYawRate = 0.8;  // rad/s, about the sensor z axis

// SourceDriver with what Init would set up for a lidar, minus the lidar
class PublishingDriver : public SourceDriver
{
public:
  PublishingDriver(const std::shared_ptr<rclcpp::Node>& node, int slices, bool deskew) : SourceDriver(DATA_FROM_LIDAR)
  {
    node_ptr_ = node;
    frame_id_ = "hesai_link";
    slices_per_rotation_ = slices;
    deskew_ = deskew;
    driver_ptr_ = std::make_shared<HesaiLidarSdk<LidarPointXYZIRT>>();
    pub_ = node->create_publisher<PointCloud2>("points_raw", 10);
    if (slices > 1) slices_pub_ = node->create_publisher<PointCloud2>("points_raw_slices", rclcpp::SensorDataQoS().keep_last(4));
  }
  using SourceDriver::SendPointCloud;
  void AddGyro(double time, const Eigen::Vector3d& rate) { scan_deskew_.AddGyro(time, rate); }
};

double Seconds(const builtin_interfaces::msg::Time& stamp)
{
  return stamp.sec + stamp.nanosec * 1e-9;
}

// Points along a ray that sweeps once around over [start, end]
std::vector<LidarPointXYZIRT> SweepPoints(double start, double end, int count)
{
  std::vector<LidarPointXYZIRT> points(count);
  for (int i = 0; i < count; ++i) {
    const double fraction = static_cast<double>(i) / (count - 1);
    const double angle = 2.0 * M_PI * fraction;
    points[i].x = static_cast<float>(3.0 * std::cos(angle));
    points[i].y = static_cast<float>(3.0 * std::sin(angle));
    points[i].z = static_cast<float>(0.1 * i / count);
    points[i].intensity = static_cast<uint8_t>(i % 256);
    points[i].ring = static_cast<uint16_t>(i % 128);
    points[i].timestamp = start + (end - start) * fraction;
  }
  return points;
}

std::vector<CloudPoint> Points(const PointCloud2& cloud)
{
  std::vector<CloudPoint> points;
  for (size_t i = 0; i < hesai_ros_driver::PointCount(cloud); ++i) {
    points.push_back(hesai_ros_driver::ReadPoint(cloud.data.data() + i * sizeof(CloudPoint)));
  }
  return points;
}

class PointCloudPublishTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::InitOptions options;
    // A domain of its own, so no other process on this host sees these topics or publishes on them
    options.set_domain_id(200 + getpid() % 30);
    rclcpp::init(0, nullptr, options);
  }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("point_cloud_publish_test");
    rotation_sub_ = node_->create_subscription<PointCloud2>("points_raw", 10,
                                                            [this](PointCloud2::ConstSharedPtr cloud) { rotations_.push_back(*cloud); });
    slice_sub_ = node_->create_subscription<PointCloud2>("points_raw_slices", rclcpp::SensorDataQoS().keep_last(10),
                                                         [this](PointCloud2::ConstSharedPtr cloud) { slices_.push_back(*cloud); });
  }

  void Send(PublishingDriver& driver, const std::vector<LidarPointXYZIRT>& points, double start, double end)
  {
    LidarDecodedFrame<LidarPointXYZIRT> frame(1, static_cast<uint16_t>(points.size()));
    std::copy(points.begin(), points.end(), frame.points);
    frame.points_num = static_cast<uint32_t>(points.size());
    frame.frame_start_timestamp = start;
    frame.frame_end_timestamp = end;
    driver.SendPointCloud(frame);
  }

  void SpinUntil(size_t rotations, size_t slices)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while ((rotations_.size() < rotations || slices_.size() < slices) && std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(node_);
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  }

  static void FeedGyro(PublishingDriver& driver)
  {
    for (double t = kScanStart - 0.2; t < kScanStart + kRotationSeconds + 0.2; t += 0.005) {
      driver.AddGyro(t, Eigen::Vector3d(0.0, 0.0, kYawRate));
    }
  }

  static hesai_ros_driver::ScanDeskew Deskew(double start, double end)
  {
    hesai_ros_driver::ScanDeskew deskew;
    for (double t = kScanStart - 0.2; t < kScanStart + kRotationSeconds + 0.2; t += 0.005) {
      deskew.AddGyro(t, Eigen::Vector3d(0.0, 0.0, kYawRate));
    }
    EXPECT_TRUE(deskew.Prepare(start, end, Eigen::Vector3d::Zero()));
    return deskew;
  }

  // The published points are the decoded ones, deskewed with deskew when given, timed from stamp. An assembled rotation is
  // deskewed at its points' float32 times from its start (rotation_start), which right at a deskew bin edge can pick the
  // neighbouring bin from the decoded time
  static void ExpectPoints(const PointCloud2& cloud, const std::vector<LidarPointXYZIRT>& decoded,
                           const hesai_ros_driver::ScanDeskew* deskew, double stamp, std::optional<double> rotation_start = std::nullopt)
  {
    EXPECT_NEAR(Seconds(cloud.header.stamp), stamp, 1e-6);
    EXPECT_EQ(cloud.header.frame_id, "hesai_link");
    const std::vector<CloudPoint> points = Points(cloud);
    ASSERT_EQ(points.size(), decoded.size());
    for (size_t i = 0; i < points.size(); ++i) {
      float x = decoded[i].x, y = decoded[i].y, z = decoded[i].z;
      const double time = decoded[i].timestamp;
      if (deskew) deskew->Apply(rotation_start ? *rotation_start + static_cast<float>(time - *rotation_start) : time, x, y, z);
      EXPECT_NEAR(points[i].x, x, 1e-4) << i;
      EXPECT_NEAR(points[i].y, y, 1e-4) << i;
      EXPECT_NEAR(points[i].z, z, 1e-4) << i;
      EXPECT_EQ(points[i].intensity, static_cast<float>(decoded[i].intensity));
      EXPECT_EQ(points[i].ring, decoded[i].ring);
      EXPECT_NEAR(points[i].time, decoded[i].timestamp - stamp, 1e-6) << i;
    }
  }

  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::Subscription<PointCloud2>::SharedPtr rotation_sub_;
  rclcpp::Subscription<PointCloud2>::SharedPtr slice_sub_;
  std::vector<PointCloud2> rotations_;
  std::vector<PointCloud2> slices_;
};

TEST(CloudLayoutTest, DescribesTheCloudPointStruct)
{
  PointCloud2 cloud;
  hesai_ros_driver::InitCloud(cloud, "hesai_link");
  EXPECT_EQ(cloud.point_step, 24u);
  const std::vector<std::string> names = {"x", "y", "z", "intensity", "ring", "time"};
  const std::vector<uint32_t> offsets = {0, 4, 8, 12, 16, 20};
  ASSERT_EQ(cloud.fields.size(), names.size());
  for (size_t i = 0; i < names.size(); ++i) {
    EXPECT_EQ(cloud.fields[i].name, names[i]);
    EXPECT_EQ(cloud.fields[i].offset, offsets[i]);
    EXPECT_EQ(cloud.fields[i].datatype, names[i] == "ring" ? sensor_msgs::msg::PointField::UINT16 : sensor_msgs::msg::PointField::FLOAT32);
  }

  uint8_t* data = hesai_ros_driver::AddPoints(cloud, 2);
  hesai_ros_driver::WritePoint(data, CloudPoint{1.0f, 2.0f, 3.0f, 40.0f, 17, 0, -0.05f});
  hesai_ros_driver::WritePoint(data + sizeof(CloudPoint), CloudPoint{4.0f, 5.0f, 6.0f, 80.0f, 99, 0, -0.01f});
  EXPECT_EQ(cloud.width, 2u);
  EXPECT_EQ(cloud.row_step, 48u);
  sensor_msgs::PointCloud2ConstIterator<float> z(cloud, "z"), time(cloud, "time"), intensity(cloud, "intensity");
  sensor_msgs::PointCloud2ConstIterator<uint16_t> ring(cloud, "ring");
  ++z, ++time, ++intensity, ++ring;
  EXPECT_FLOAT_EQ(*z, 6.0f);
  EXPECT_FLOAT_EQ(*time, -0.01f);
  EXPECT_FLOAT_EQ(*intensity, 80.0f);
  EXPECT_EQ(*ring, 99);
}

TEST_F(PointCloudPublishTest, WholeRotationIsDeskewedToItsEnd)
{
  PublishingDriver driver(node_, 1, true);
  FeedGyro(driver);
  const double end = kScanStart + kRotationSeconds;
  const std::vector<LidarPointXYZIRT> points = SweepPoints(kScanStart, end, 2000);
  Send(driver, points, kScanStart, end);
  SpinUntil(1, 0);
  ASSERT_EQ(rotations_.size(), 1u);
  const hesai_ros_driver::ScanDeskew deskew = Deskew(kScanStart, end);
  ExpectPoints(rotations_[0], points, &deskew, end);
}

TEST_F(PointCloudPublishTest, WithoutGyroTheRotationIsStampedAtItsStartAsMeasured)
{
  PublishingDriver driver(node_, 1, true);
  const double end = kScanStart + kRotationSeconds;
  const std::vector<LidarPointXYZIRT> points = SweepPoints(kScanStart, end, 2000);
  Send(driver, points, kScanStart, end);
  SpinUntil(1, 0);
  ASSERT_EQ(rotations_.size(), 1u);
  ExpectPoints(rotations_[0], points, nullptr, kScanStart);
}

TEST_F(PointCloudPublishTest, SlicesAreDeskewedToTheirEndsAndTheRotationToItsEnd)
{
  constexpr int kSlices = 4;
  PublishingDriver driver(node_, kSlices, true);
  FeedGyro(driver);
  std::vector<LidarPointXYZIRT> rotation;
  std::vector<std::vector<LidarPointXYZIRT>> slice_points;
  for (int slice = 0; slice < kSlices; ++slice) {
    const double start = kScanStart + kRotationSeconds * slice / kSlices;
    const double end = kScanStart + kRotationSeconds * (slice + 1) / kSlices;
    slice_points.push_back(SweepPoints(start, end, kPointsPerSlice));
    rotation.insert(rotation.end(), slice_points.back().begin(), slice_points.back().end());
    Send(driver, slice_points.back(), start, end);
  }
  SpinUntil(1, kSlices);
  ASSERT_EQ(slices_.size(), static_cast<size_t>(kSlices));
  for (int slice = 0; slice < kSlices; ++slice) {
    const double start = kScanStart + kRotationSeconds * slice / kSlices;
    const double end = kScanStart + kRotationSeconds * (slice + 1) / kSlices;
    const hesai_ros_driver::ScanDeskew deskew = Deskew(start, end);
    ExpectPoints(slices_[slice], slice_points[slice], &deskew, end);
  }
  ASSERT_EQ(rotations_.size(), 1u);
  const hesai_ros_driver::ScanDeskew deskew = Deskew(kScanStart, kScanStart + kRotationSeconds);
  ExpectPoints(rotations_[0], rotation, &deskew, kScanStart + kRotationSeconds, kScanStart);
}

TEST_F(PointCloudPublishTest, ANewRotationStartsAfterEveryNSlices)
{
  constexpr int kSlices = 2;
  PublishingDriver driver(node_, kSlices, false);
  for (int slice = 0; slice < 2 * kSlices; ++slice) {
    const double start = kScanStart + kRotationSeconds * slice / kSlices;
    const double end = kScanStart + kRotationSeconds * (slice + 1) / kSlices;
    Send(driver, SweepPoints(start, end, kPointsPerSlice), start, end);
  }
  SpinUntil(2, 2 * kSlices);
  ASSERT_EQ(rotations_.size(), 2u);
  EXPECT_EQ(rotations_[0].width, static_cast<uint32_t>(kSlices * kPointsPerSlice));
  EXPECT_EQ(rotations_[1].width, static_cast<uint32_t>(kSlices * kPointsPerSlice));
  EXPECT_NEAR(Seconds(rotations_[1].header.stamp), kScanStart + kRotationSeconds, 1e-6);
  // Not deskewed: stamped at the start, points timed from there
  EXPECT_NEAR(Points(rotations_[1]).front().time, 0.0, 1e-6);
}

}  // namespace
