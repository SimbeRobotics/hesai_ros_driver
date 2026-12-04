/************************************************************************************************
  Copyright (C) 2026 Simbe Robotics, Inc.
  All rights reserved.

  The point layout the ROS 2 driver publishes, 24 bytes a point: x, y, z, intensity float32 at 0, 4, 8, 12, ring uint16 at 16,
  and time float32 at 20, seconds from the cloud's stamp (the velodyne / LIO "time" convention). Points are written whole into
  the message buffer, never field by field.
************************************************************************************************/
#pragma once

#include <sensor_msgs/msg/point_cloud2.hpp>

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>

namespace hesai_ros_driver
{

struct CloudPoint
{
  float x;
  float y;
  float z;
  float intensity;
  uint16_t ring;
  uint16_t padding;
  float time;
};
static_assert(sizeof(CloudPoint) == 24, "CloudPoint is the published point_step");

// An empty cloud in the CloudPoint layout
inline void InitCloud(sensor_msgs::msg::PointCloud2& cloud, const std::string& frame_id)
{
  using sensor_msgs::msg::PointField;
  auto field = [](const char* name, uint32_t offset, uint8_t datatype) {
    PointField f;
    f.name = name;
    f.offset = offset;
    f.datatype = datatype;
    f.count = 1;
    return f;
  };
  cloud.header.frame_id = frame_id;
  cloud.fields = {field("x", offsetof(CloudPoint, x), PointField::FLOAT32),
                  field("y", offsetof(CloudPoint, y), PointField::FLOAT32),
                  field("z", offsetof(CloudPoint, z), PointField::FLOAT32),
                  field("intensity", offsetof(CloudPoint, intensity), PointField::FLOAT32),
                  field("ring", offsetof(CloudPoint, ring), PointField::UINT16),
                  field("time", offsetof(CloudPoint, time), PointField::FLOAT32)};
  cloud.height = 1;
  cloud.width = 0;
  cloud.point_step = sizeof(CloudPoint);
  cloud.row_step = 0;
  cloud.is_bigendian = false;
  cloud.is_dense = false;
  cloud.data.clear();
}

inline size_t PointCount(const sensor_msgs::msg::PointCloud2& cloud)
{
  return cloud.data.size() / sizeof(CloudPoint);
}

// Grows the cloud by count points and returns where the first new one goes; reserve ahead to keep this from reallocating
inline uint8_t* AddPoints(sensor_msgs::msg::PointCloud2& cloud, size_t count)
{
  const size_t first = cloud.data.size();
  cloud.data.resize(first + count * sizeof(CloudPoint));
  cloud.width = static_cast<uint32_t>(PointCount(cloud));
  cloud.row_step = cloud.width * cloud.point_step;
  return cloud.data.data() + first;
}

inline CloudPoint ReadPoint(const uint8_t* data)
{
  CloudPoint point;
  std::memcpy(&point, data, sizeof(point));
  return point;
}

inline void WritePoint(uint8_t* data, const CloudPoint& point)
{
  std::memcpy(data, &point, sizeof(point));
}

}  // namespace hesai_ros_driver
