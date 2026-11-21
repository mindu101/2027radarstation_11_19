#pragma once
#include <cmath>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <stdexcept>
#include <string>
#include <vector>

namespace et3 {
using Cloud = pcl::PointCloud<pcl::PointXYZ>;
inline void require(bool ok, const std::string &what) {
  if (!ok)
    throw std::runtime_error(what);
}
inline double number(ros::NodeHandle &nh, const std::string &key,
                     double fallback, double minimum = 0.0,
                     bool inclusive = false) {
  double v;
  nh.param(key, v, fallback);
  require(std::isfinite(v) && (inclusive ? v >= minimum : v > minimum),
          "invalid parameter: " + nh.resolveName(key));
  return v;
}
inline int integer(ros::NodeHandle &nh, const std::string &key, int fallback,
                   int minimum = 1) {
  int v;
  nh.param(key, v, fallback);
  require(v >= minimum, "invalid parameter: " + nh.resolveName(key));
  return v;
}
inline std::string str(ros::NodeHandle &nh, const std::string &key,
                       const std::string &fallback) {
  std::string v;
  nh.param(key, v, fallback);
  require(!v.empty(), "empty parameter: " + key);
  return v;
}
inline std::vector<double> vector3(ros::NodeHandle &nh, const std::string &key,
                                   std::vector<double> fallback) {
  std::vector<double> v;
  if (!nh.getParam(key, v))
    v = fallback;
  require(v.size() == 3, "expected three values: " + key);
  for (double n : v)
    require(std::isfinite(n), "non-finite vector: " + key);
  return v;
}
inline Cloud::Ptr decode(const sensor_msgs::PointCloud2 &msg) {
  // 拒绝缺少 XYZ 的消息，避免 PCL 默认填零后产生虚假目标；仅保留有限点。
  for (const char *name : {"x", "y", "z"}) {
    bool found = false;
    for (const auto &f : msg.fields)
      if (f.name == name && f.datatype == sensor_msgs::PointField::FLOAT32)
        found = true;
    require(found, std::string("PointCloud2 needs FLOAT32 field: ") + name);
  }
  require(msg.row_step >= msg.width * msg.point_step &&
              msg.data.size() >= static_cast<size_t>(msg.row_step) * msg.height,
          "truncated PointCloud2");
  Cloud raw;
  pcl::fromROSMsg(msg, raw);
  Cloud::Ptr out(new Cloud);
  out->reserve(raw.size());
  for (const auto &p : raw)
    if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z))
      out->push_back(p);
  out->is_dense = true;
  return out;
}
inline sensor_msgs::PointCloud2 encode(const Cloud &cloud,
                                       const std_msgs::Header &header) {
  sensor_msgs::PointCloud2 msg;
  pcl::toROSMsg(cloud, msg);
  msg.header = header;
  return msg;
}
inline Cloud::Ptr voxel(const Cloud::Ptr &in, double leaf) {
  if (leaf <= 0 || in->empty())
    return in;
  pcl::VoxelGrid<pcl::PointXYZ> filter;
  filter.setInputCloud(in);
  filter.setLeafSize(leaf, leaf, leaf);
  Cloud::Ptr out(new Cloud);
  filter.filter(*out);
  return out;
}
inline bool fresh(const std_msgs::Header &h, const std::string &frame,
                  ros::Time &previous) {
  if (h.frame_id != frame || h.stamp.isZero() ||
      (!previous.isZero() && h.stamp <= previous)) {
    ROS_WARN_THROTTLE(2.0,
                      "Dropping wrong frame, zero/duplicate/out-of-order stamp "
                      "(expected %s, got %s)",
                      frame.c_str(), h.frame_id.c_str());
    return false;
  }
  previous = h.stamp;
  return true;
}
} // namespace et3
