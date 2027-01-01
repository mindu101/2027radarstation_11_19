#pragma once

#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <pcl/common/common.h>
#include <pcl/filters/voxel_grid.h>

namespace et3 {

using Cloud = pcl::PointCloud<pcl::PointXYZ>;

// PCL VoxelGrid 使用 int32 线性索引，超界时会直接返回未压缩的输入。
// 大范围稀疏云只按实际占用的三维格子求重心，保持请求的分辨率。
inline Cloud::Ptr downsamplePointCloud(const Cloud::Ptr &cloud,
                                       double voxel_size) {
  if (voxel_size <= 0 || cloud->empty())
    return cloud;
  Cloud::Ptr output(new Cloud);
  Eigen::Vector4f lo, hi;
  pcl::getMinMax3D(*cloud, lo, hi);
  const float scale = 1.0f / static_cast<float>(voxel_size);
  const double limit = std::numeric_limits<int>::max();
  double cells = 1;
  bool fits = true;
  for (int i = 0; i < 3; ++i) {
    const double first = std::floor(lo[i] * scale);
    const double last = std::floor(hi[i] * scale);
    cells *= last - first + 1;
    fits = fits && first >= -limit && last <= limit && cells <= limit;
  }
  if (fits) {
    pcl::VoxelGrid<pcl::PointXYZ> filter;
    filter.setInputCloud(cloud);
    filter.setLeafSize(voxel_size, voxel_size, voxel_size);
    filter.filter(*output);
    return output;
  }

  struct Centroid {
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    std::size_t count = 0;
  };
  std::map<std::array<double, 3>, Centroid> bins;
  for (const auto &p : *cloud) {
    if (!p.getVector3fMap().allFinite())
      continue;
    auto &bin =
        bins[{{std::floor(p.z / voxel_size), std::floor(p.y / voxel_size),
               std::floor(p.x / voxel_size)}}];
    bin.sum += p.getVector3fMap().cast<double>();
    ++bin.count;
  }
  output->reserve(bins.size());
  for (const auto &entry : bins) {
    const auto &bin = entry.second;
    pcl::PointXYZ point;
    point.getVector3fMap() = (bin.sum / bin.count).cast<float>();
    output->push_back(point);
  }
  output->header = cloud->header;
  output->sensor_origin_ = cloud->sensor_origin_;
  output->sensor_orientation_ = cloud->sensor_orientation_;
  return output;
}
} // namespace et3
