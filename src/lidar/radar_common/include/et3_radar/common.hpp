// 来源：本工程对 roscpp 参数、点云转换和输入检查的共享封装。
#pragma once

#include <algorithm>
#include <cmath>
#include <et3_radar/voxel.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <stdexcept>
#include <string>
#include <vector>

namespace et3 {

inline void require(bool condition, const std::string &error_message) {
  if (!condition) {
    throw std::runtime_error(error_message);
  }
}

// 浮点参数必须有限。allow_minimum 为 true 时允许取下限，例如体素边长为 0
// 表示禁用。
inline double readNumberParameter(ros::NodeHandle &node_handle,
                                  const std::string &parameter_name,
                                  double default_value, double minimum = 0.0,
                                  bool allow_minimum = false) {
  double value;
  node_handle.param(parameter_name, value, default_value);
  const bool meets_minimum = allow_minimum ? value >= minimum : value > minimum;
  require(std::isfinite(value) && meets_minimum,
          "invalid parameter: " + node_handle.resolveName(parameter_name));
  return value;
}

inline int readIntegerParameter(ros::NodeHandle &node_handle,
                                const std::string &parameter_name,
                                int default_value, int minimum = 1) {
  int value;
  node_handle.param(parameter_name, value, default_value);
  require(value >= minimum,
          "invalid parameter: " + node_handle.resolveName(parameter_name));
  return value;
}

inline std::string readStringParameter(ros::NodeHandle &node_handle,
                                       const std::string &parameter_name,
                                       const std::string &default_value) {
  std::string value;
  node_handle.param(parameter_name, value, default_value);
  require(!value.empty(), "empty parameter: " + parameter_name);
  return value;
}

inline std::vector<double>
readThreeValueParameter(ros::NodeHandle &node_handle,
                        const std::string &parameter_name,
                        const std::vector<double> &default_value) {
  std::vector<double> values;
  if (!node_handle.getParam(parameter_name, values)) {
    values = default_value;
  }
  require(values.size() == 3, "expected three values: " + parameter_name);
  for (const double value : values) {
    require(std::isfinite(value), "non-finite vector: " + parameter_name);
  }
  return values;
}

inline Cloud::Ptr decodePointCloud(const sensor_msgs::PointCloud2 &message) {
  // 转换前确认 XYZ 字段存在，避免缺失坐标被误读为 0。
  for (const char *coordinate_name : {"x", "y", "z"}) {
    bool found = false;
    for (const auto &field : message.fields) {
      const bool matches_coordinate = field.name == coordinate_name;
      const bool is_float = field.datatype == sensor_msgs::PointField::FLOAT32;
      if (matches_coordinate && is_float && field.count == 1 &&
          static_cast<size_t>(field.offset) + sizeof(float) <=
              message.point_step) {
        found = true;
      }
    }
    require(found,
            std::string("PointCloud2 needs FLOAT32 field: ") + coordinate_name);
  }

  // row_step 包含可能的行填充。宽度给出的有效点数据必须能放进一行。
  const auto point_bytes_per_row =
      static_cast<size_t>(message.width) * message.point_step;
  const auto expected_data_size =
      static_cast<size_t>(message.row_step) * message.height;
  const bool valid_row_size = message.row_step >= point_bytes_per_row;
  const bool complete_data = message.data.size() >= expected_data_size;
  require(valid_row_size && complete_data, "truncated PointCloud2");

  Cloud::Ptr finite_cloud(new Cloud);
  pcl::fromROSMsg(message, *finite_cloud);
  auto &points = finite_cloud->points;
  points.erase(std::remove_if(points.begin(), points.end(),
                              [](const pcl::PointXYZ &point) {
                                return !point.getVector3fMap().allFinite();
                              }),
               points.end());
  finite_cloud->width = points.size();
  finite_cloud->height = 1;
  // PCL 的 is_dense 表示不存在 NaN/Inf，与点在空间中有多密无关。
  finite_cloud->is_dense = true;
  return finite_cloud;
}

inline sensor_msgs::PointCloud2
encodePointCloud(const Cloud &cloud, const std_msgs::Header &header) {
  sensor_msgs::PointCloud2 message;
  pcl::toROSMsg(cloud, message);
  message.header = header;
  return message;
}

// 每路消息各自记录最后一个通过校验的时间戳，拒绝重复与倒序消息。
inline bool acceptHeader(const std_msgs::Header &header,
                         const std::string &expected_frame,
                         ros::Time &previous_stamp) {
  const bool wrong_frame = header.frame_id != expected_frame;
  const bool missing_stamp = header.stamp.isZero();
  const bool repeated_or_older =
      !previous_stamp.isZero() && header.stamp <= previous_stamp;
  if (wrong_frame || missing_stamp || repeated_or_older) {
    ROS_WARN_THROTTLE(2.0,
                      "Dropping wrong frame, zero/duplicate/out-of-order stamp "
                      "(expected %s, got %s)",
                      expected_frame.c_str(), header.frame_id.c_str());
    return false;
  }
  previous_stamp = header.stamp;
  return true;
}

} // namespace et3
