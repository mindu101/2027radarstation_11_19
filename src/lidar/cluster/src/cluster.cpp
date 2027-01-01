// 来源：参考 T-DT lidar/cluster 与 radar_learning 的 PCL 欧式聚类，适配本工程双频检测框。
#include <algorithm>
#include <et3_radar/common.hpp>
#include <et3_radar_msgs/CloudWindow.h>
#include <et3_radar_msgs/DetectionArray.h>
#include <limits>
#include <map>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>
#include <visualization_msgs/MarkerArray.h>

class Cluster {
  using DetectionArray = et3_radar_msgs::DetectionArray;
  static constexpr auto kHighFrequency = DetectionArray::HIGH;
  static constexpr auto kLowFrequency = DetectionArray::LOW;

  ros::NodeHandle node_handle_, private_handle_{"~"};
  ros::Subscriber high_cloud_subscriber_, low_cloud_subscriber_;
  ros::Publisher detection_publishers_[2], marker_publishers_[2];
  std::string map_frame_;
  ros::Time previous_cloud_stamps_[2];
  ros::SteadyTime last_report_[2];
  double cluster_tolerances_[2], marker_lifetimes_[2], minimum_bottom_height_,
      maximum_bottom_height_;
  int minimum_cluster_points_[2], maximum_cluster_points_;
  std::vector<double> minimum_cluster_size_, maximum_cluster_size_;
  bool size_filter_enabled_, ground_filter_enabled_;
  bool compensate_motion_;

  // 低频窗口按帧拟合 XY 匀速运动，避免点数多的帧主导结果。
  // 只对有持续支持的直线运动补偿，时间基准取簇内最新实测点。
  static void alignMovingCluster(const et3::Cloud &cloud,
                                 const std::vector<int> &indices,
                                 const std::vector<ros::Time> &stamps,
                                 ros::Time latest, Eigen::Vector3f &lower,
                                 Eigen::Vector3f &upper) {
    struct Slice {
      Eigen::Vector2d sum = Eigen::Vector2d::Zero();
      int count = 0;
    };
    std::map<ros::Time, Slice> slices;
    for (int i : indices) {
      auto &slice = slices[stamps[i]];
      slice.sum += cloud[i].getVector3fMap().head<2>().cast<double>();
      ++slice.count;
    }
    if (slices.size() < 4 || slices.begin()->first.isZero())
      return;
    const double span = (latest - slices.begin()->first).toSec();
    if (span < 0.15)
      return;

    double sum_t = 0, sum_tt = 0, sum_pp = 0;
    Eigen::Vector2d sum_p = Eigen::Vector2d::Zero();
    Eigen::Vector2d sum_tp = Eigen::Vector2d::Zero();
    for (const auto &entry : slices) {
      if (entry.second.count < 3)
        return;
      const double t = (entry.first - latest).toSec();
      const Eigen::Vector2d p = entry.second.sum / entry.second.count;
      sum_t += t;
      sum_tt += t * t;
      sum_p += p;
      sum_pp += p.squaredNorm();
      sum_tp += t * p;
    }
    const double n = slices.size();
    const double variance_t = sum_tt - sum_t * sum_t / n;
    const double variance_p = sum_pp - sum_p.squaredNorm() / n;
    if (variance_t <= 0 || variance_p <= 0)
      return;
    const Eigen::Vector2d velocity =
        (sum_tp - sum_p * (sum_t / n)) / variance_t;
    const double residual = variance_p - velocity.squaredNorm() * variance_t;
    // 位移至少 15 cm，速度不超过 6 m/s，R² >= 0.90 且拟合 RMS <= 6 cm。
    if (velocity.norm() * span < 0.15 || velocity.norm() > 6.0 ||
        residual > 0.10 * variance_p || residual > n * 0.06 * 0.06)
      return;

    Eigen::Vector2f lo =
        Eigen::Vector2f::Constant(std::numeric_limits<float>::max());
    Eigen::Vector2f hi = -lo;
    for (int i : indices) {
      const Eigen::Vector2f shifted =
          cloud[i].getVector3fMap().head<2>() +
          (velocity * (latest - stamps[i]).toSec()).cast<float>();
      lo = lo.cwiseMin(shifted);
      hi = hi.cwiseMax(shifted);
    }
    if ((hi - lo).squaredNorm() < (upper - lower).head<2>().squaredNorm()) {
      lower.head<2>() = lo;
      upper.head<2>() = hi;
    }
  }

  void processCloudWindow(const et3_radar_msgs::CloudWindow::ConstPtr &window,
                          int source) {
    if (!et3::acceptHeader(window->cloud.header, map_frame_,
                           previous_cloud_stamps_[source]))
      return;
    try {
      const auto started = ros::SteadyTime::now();
      auto cloud = et3::decodePointCloud(window->cloud);
      const bool has_point_stamps = !window->point_stamps.empty();
      if (has_point_stamps) {
        // 逐点时间戳与原始点的位置一一对应。若解码删过无效点，索引已不再对齐。
        const auto original_point_count =
            static_cast<size_t>(window->cloud.width) * window->cloud.height;
        const bool stamps_match = window->point_stamps.size() == cloud->size();
        const bool all_points_retained = cloud->size() == original_point_count;
        et3::require(stamps_match && all_points_retained,
                     "point_stamps must align with finite cloud points");
      }
      const bool is_high_frequency = source == kHighFrequency;
      et3_radar_msgs::DetectionArray output;
      output.header = window->cloud.header;
      output.source = source;
      output.window_start = window->window_start;
      output.frame_count = window->frame_count;
      std::vector<pcl::PointIndices> clusters;
      if (!cloud->empty()) {
        pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(
            new pcl::search::KdTree<pcl::PointXYZ>);
        tree->setInputCloud(cloud);
        pcl::EuclideanClusterExtraction<pcl::PointXYZ> extraction;
        extraction.setSearchMethod(tree);
        extraction.setInputCloud(cloud);
        extraction.setClusterTolerance(cluster_tolerances_[source]);
        extraction.setMinClusterSize(minimum_cluster_points_[source]);
        extraction.setMaxClusterSize(maximum_cluster_points_);
        extraction.extract(clusters);
      }
      visualization_msgs::MarkerArray marker_array;
      visualization_msgs::Marker clear_marker;
      clear_marker.header = output.header;
      clear_marker.action = visualization_msgs::Marker::DELETEALL;
      marker_array.markers.push_back(clear_marker);
      for (const auto &cluster : clusters) {
        Eigen::Vector3f lower_corner =
            cloud->points[cluster.indices.front()].getVector3fMap();
        Eigen::Vector3f upper_corner = lower_corner;
        ros::Time latest =
            has_point_stamps ? ros::Time() : window->cloud.header.stamp;
        for (const int point_index : cluster.indices) {
          if (has_point_stamps)
            latest = std::max(latest, window->point_stamps[point_index]);
          const auto coordinates = cloud->points[point_index].getVector3fMap();
          lower_corner = lower_corner.cwiseMin(coordinates);
          upper_corner = upper_corner.cwiseMax(coordinates);
        }
        if (compensate_motion_ && !is_high_frequency && has_point_stamps &&
            cluster.indices.size() >= 12 &&
            latest <= window->cloud.header.stamp)
          alignMovingCluster(*cloud, cluster.indices, window->point_stamps,
                             latest, lower_corner, upper_corner);
        const Eigen::Vector3f size = upper_corner - lower_corner;
        const Eigen::Vector3f center = (lower_corner + upper_corner) * 0.5f;

        // 在 map 下用轴对齐框筛选。XY 按长短边排序，避免旋转 90°
        // 后长宽门限被互换。
        const double long_side = std::max(size.x(), size.y());
        const double short_side = std::min(size.x(), size.y());
        const double dimensions[] = {long_side, short_side, size.z()};
        bool accepted = true;
        if (size_filter_enabled_) {
          for (int dimension = 0; dimension < 3; ++dimension) {
            const bool within_size_limits =
                dimensions[dimension] >= minimum_cluster_size_[dimension] &&
                dimensions[dimension] <= maximum_cluster_size_[dimension];
            if (!within_size_limits) {
              accepted = false;
              break;
            }
          }
        }

        // 地面筛选看框底的 Z 值，尺寸筛选中的高度看框的 Z 跨度。
        const double bottom_height = lower_corner.z();
        const bool within_ground_limits =
            bottom_height >= minimum_bottom_height_ &&
            bottom_height <= maximum_bottom_height_;
        if (!accepted || (ground_filter_enabled_ && !within_ground_limits)) {
          continue;
        }
        et3_radar_msgs::Detection detection;
        detection.position.x = center.x();
        detection.position.y = center.y();
        detection.position.z = center.z();
        detection.size.x = size.x();
        detection.size.y = size.y();
        detection.size.z = size.z();
        detection.point_count = cluster.indices.size();
        detection.latest_stamp = latest;
        output.detections.push_back(detection);
        visualization_msgs::Marker box;
        box.header = output.header;
        box.ns = is_high_frequency ? "high_observation" : "low_observation";
        box.id = output.detections.size();
        box.type = visualization_msgs::Marker::CUBE;
        box.action = visualization_msgs::Marker::ADD;
        box.pose.position = detection.position;
        box.pose.orientation.w = 1;
        box.scale.x = std::max(0.02, detection.size.x);
        box.scale.y = std::max(0.02, detection.size.y);
        box.scale.z = std::max(0.02, detection.size.z);
        box.color.r = is_high_frequency ? 0.0 : 1.0;
        box.color.g = is_high_frequency ? 0.85 : 0.45;
        box.color.b = is_high_frequency ? 1.0 : 0.05;
        box.color.a = 0.35;
        box.lifetime = ros::Duration(marker_lifetimes_[source]);
        marker_array.markers.push_back(box);
      }
      // 即使无候选也发布空数组；跟踪器才知道这一来源确实发生了漏检。
      const auto finished = ros::SteadyTime::now();
      // 两个窗口各自限频，避免高频回调遮住低频聚类结果。
      if ((finished - last_report_[source]).toSec() >= 1.0) {
        last_report_[source] = finished;
        ROS_INFO("[CLUSTER/%s] points=%zu clusters=%zu detections=%zu process=%.2f ms",
                 is_high_frequency ? "high" : "low", cloud->size(), clusters.size(),
                 output.detections.size(), (finished - started).toSec() * 1000);
      }
      detection_publishers_[source].publish(output);
      marker_publishers_[source].publish(marker_array);
      ROS_DEBUG("%s: %zu points -> %zu detections",
                is_high_frequency ? "high" : "low", cloud->size(),
                output.detections.size());
    } catch (const std::exception &error) {
      ROS_ERROR_THROTTLE(2, "Cluster: %s", error.what());
    }
  }
  void high(const et3_radar_msgs::CloudWindow::ConstPtr &window) {
    processCloudWindow(window, kHighFrequency);
  }
  void low(const et3_radar_msgs::CloudWindow::ConstPtr &window) {
    processCloudWindow(window, kLowFrequency);
  }

public:
  Cluster() {
    map_frame_ = et3::readStringParameter(node_handle_, "map_frame", "map");
    cluster_tolerances_[kHighFrequency] =
        et3::readNumberParameter(private_handle_, "high_tolerance", 0.25);
    cluster_tolerances_[kLowFrequency] =
        et3::readNumberParameter(private_handle_, "low_tolerance", 0.35);
    minimum_cluster_points_[kHighFrequency] =
        et3::readIntegerParameter(private_handle_, "high_min_points", 6);
    minimum_cluster_points_[kLowFrequency] =
        et3::readIntegerParameter(private_handle_, "low_min_points", 6);
    maximum_cluster_points_ =
        et3::readIntegerParameter(private_handle_, "max_points", 100000);
    et3::require(
        maximum_cluster_points_ >= minimum_cluster_points_[kHighFrequency] &&
            maximum_cluster_points_ >= minimum_cluster_points_[kLowFrequency],
        "max_points smaller than min_points");
    marker_lifetimes_[kHighFrequency] =
        et3::readNumberParameter(private_handle_, "high_marker_lifetime", 0.3);
    marker_lifetimes_[kLowFrequency] =
        et3::readNumberParameter(private_handle_, "low_marker_lifetime", 1.5);
    minimum_cluster_size_ = et3::readThreeValueParameter(
        private_handle_, "min_size", {0.1, 0.08, 0.08});
    maximum_cluster_size_ = et3::readThreeValueParameter(
        private_handle_, "max_size", {2.0, 1.5, 1.8});
    for (int i = 0; i < 3; ++i)
      et3::require(minimum_cluster_size_[i] >= 0 &&
                       maximum_cluster_size_[i] >= minimum_cluster_size_[i],
                   "invalid size limits");
    private_handle_.param("compensate_low_motion", compensate_motion_, true);
    private_handle_.param("enable_size_filter", size_filter_enabled_, true);
    private_handle_.param("enable_ground_filter", ground_filter_enabled_, true);
    private_handle_.param("min_bottom_height", minimum_bottom_height_, -0.15);
    private_handle_.param("max_bottom_height", maximum_bottom_height_, 0.5);
    et3::require(std::isfinite(minimum_bottom_height_) &&
                     std::isfinite(maximum_bottom_height_) &&
                     maximum_bottom_height_ >= minimum_bottom_height_,
                 "invalid ground height limits");
    detection_publishers_[kHighFrequency] =
        node_handle_.advertise<et3_radar_msgs::DetectionArray>(
            "detections/high", 10);
    detection_publishers_[kLowFrequency] =
        node_handle_.advertise<et3_radar_msgs::DetectionArray>("detections/low",
                                                               10);
    marker_publishers_[kHighFrequency] =
        node_handle_.advertise<visualization_msgs::MarkerArray>("markers/high",
                                                                2);
    marker_publishers_[kLowFrequency] =
        node_handle_.advertise<visualization_msgs::MarkerArray>("markers/low",
                                                                2);
    high_cloud_subscriber_ =
        node_handle_.subscribe("foreground/high", 3, &Cluster::high, this);
    low_cloud_subscriber_ =
        node_handle_.subscribe("foreground/low", 3, &Cluster::low, this);
  }
};
int main(int argc, char **argv) {
  ros::init(argc, argv, "cluster");
  try {
    Cluster node;
    ros::spin();
  } catch (const std::exception &error) {
    ROS_FATAL("%s", error.what());
    return 1;
  }
  return 0;
}
