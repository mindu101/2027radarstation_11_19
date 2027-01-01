#pragma once

#include <cmath>
#include <cstdint>
#include <pcl/kdtree/kdtree_flann.h>
#include <vector>

namespace et3 {

// 只要找到任一距离不超过阈值的背景点，就不需要再求最近邻。
// 哈希冲突只影响命中率。未命中时仍由全量 KD-tree 判定。
class BackgroundIndex {
  using Cloud = pcl::PointCloud<pcl::PointXYZ>;
  Cloud::ConstPtr cloud_;
  pcl::KdTreeFLANN<pcl::PointXYZ> tree_;
  std::vector<int> representatives_;
  double inverse_cell_size_ = 0;
  double squared_distance_ = 0;

  std::size_t slot(const pcl::PointXYZ &p) const {
    auto cell = [this](double value) -> std::uint32_t {
      const double scaled = value * inverse_cell_size_;
      if (!(scaled >= INT32_MIN && scaled <= INT32_MAX))
        return 0;
      return static_cast<std::uint32_t>(
          static_cast<std::int32_t>(std::floor(scaled)));
    };
    return ((cell(p.x) * 73856093u) ^ (cell(p.y) * 19349663u) ^
            (cell(p.z) * 83492791u)) &
           (representatives_.size() - 1);
  }

public:
  void reset(const Cloud::ConstPtr &cloud, double distance) {
    cloud_ = cloud;
    tree_.setInputCloud(cloud);
    inverse_cell_size_ = 1.0 / distance;
    squared_distance_ = distance * distance;
    std::size_t capacity = 1024;
    while (capacity < cloud->size() * 2 && capacity < (1u << 21))
      capacity *= 2;
    representatives_.assign(capacity, -1);
    for (std::size_t i = 0; i < cloud->size(); ++i)
      representatives_[slot((*cloud)[i])] = static_cast<int>(i);
  }

  bool contains(const pcl::PointXYZ &p, std::vector<int> &index,
                std::vector<float> &squared) const {
    const int candidate = representatives_[slot(p)];
    if (candidate >= 0) {
      const auto &q = (*cloud_)[candidate];
      const float dx = p.x - q.x, dy = p.y - q.y, dz = p.z - q.z;
      if (dx * dx + dy * dy + dz * dz <= squared_distance_)
        return true;
    }
    return tree_.nearestKSearch(p, 1, index, squared) > 0 &&
           squared[0] <= squared_distance_;
  }
};
} // namespace et3
