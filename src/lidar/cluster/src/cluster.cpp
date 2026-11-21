#include <algorithm>
#include <et3_radar/common.hpp>
#include <et3_radar_msgs/CloudWindow.h>
#include <et3_radar_msgs/DetectionArray.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>
#include <visualization_msgs/MarkerArray.h>

class Cluster {
  ros::NodeHandle nh_, p_{"~"};
  ros::Subscriber high_, low_;
  ros::Publisher detections_[2], markers_[2];
  std::string frame_;
  ros::Time previous_[2];
  double tolerance_[2], lifetime_[2], min_bottom_, max_bottom_;
  int minimum_[2], maximum_;
  std::vector<double> min_size_, max_size_;
  bool size_filter_, height_filter_;
  void process(const et3_radar_msgs::CloudWindow::ConstPtr &msg, int source) {
    if (!et3::fresh(msg->cloud.header, frame_, previous_[source]))
      return;
    try {
      auto cloud = et3::decode(msg->cloud);
      et3::require(msg->point_stamps.empty() ||
                       (msg->point_stamps.size() == cloud->size() &&
                        cloud->size() == static_cast<size_t>(msg->cloud.width) *
                                             msg->cloud.height),
                   "point_stamps must align with finite cloud points");
      et3_radar_msgs::DetectionArray output;
      output.header = msg->cloud.header;
      output.source = source;
      output.window_start = msg->window_start;
      output.frame_count = msg->frame_count;
      std::vector<pcl::PointIndices> groups;
      if (!cloud->empty()) {
        pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(
            new pcl::search::KdTree<pcl::PointXYZ>);
        tree->setInputCloud(cloud);
        pcl::EuclideanClusterExtraction<pcl::PointXYZ> extraction;
        extraction.setSearchMethod(tree);
        extraction.setInputCloud(cloud);
        extraction.setClusterTolerance(tolerance_[source]);
        extraction.setMinClusterSize(minimum_[source]);
        extraction.setMaxClusterSize(maximum_);
        extraction.extract(groups);
      }
      visualization_msgs::MarkerArray array;
      visualization_msgs::Marker clear;
      clear.header = output.header;
      clear.action = visualization_msgs::Marker::DELETEALL;
      array.markers.push_back(clear);
      for (const auto &group : groups) {
        Eigen::Vector3f lo = cloud->points[group.indices[0]].getVector3fMap(),
                        hi = lo;
        for (int i : group.indices) {
          lo = lo.cwiseMin(cloud->points[i].getVector3fMap());
          hi = hi.cwiseMax(cloud->points[i].getVector3fMap());
        }
        Eigen::Vector3f size = hi - lo, center = (lo + hi) * 0.5f;
        bool accepted = true;
        // AABB 在 map
        // 坐标系计算；地面判据看框底部高度，不把雷达到点的距离当作高度。 XY
        // 使用长/短边排序，降低机器人旋转 90
        // 度导致长宽互换的影响；不是兵种分类器。
        double extent[3] = {std::max(size.x(), size.y()),
                            std::min(size.x(), size.y()), size.z()};
        if (size_filter_)
          for (int i = 0; i < 3; ++i)
            accepted = accepted && extent[i] >= min_size_[i] &&
                       extent[i] <= max_size_[i];
        if (height_filter_)
          accepted = accepted && lo.z() >= min_bottom_ && lo.z() <= max_bottom_;
        if (!accepted)
          continue;
        et3_radar_msgs::Detection det;
        det.position.x = center.x();
        det.position.y = center.y();
        det.position.z = center.z();
        det.size.x = size.x();
        det.size.y = size.y();
        det.size.z = size.z();
        det.point_count = group.indices.size();
        det.latest_stamp = msg->cloud.header.stamp;
        if (!msg->point_stamps.empty()) {
          det.latest_stamp = ros::Time();
          for (int i : group.indices)
            det.latest_stamp = std::max(det.latest_stamp, msg->point_stamps[i]);
        }
        output.detections.push_back(det);
        visualization_msgs::Marker box;
        box.header = output.header;
        box.ns = source == 0 ? "high_observation" : "low_observation";
        box.id = output.detections.size();
        box.type = visualization_msgs::Marker::CUBE;
        box.action = visualization_msgs::Marker::ADD;
        box.pose.position = det.position;
        box.pose.orientation.w = 1;
        box.scale.x = std::max(0.02, det.size.x);
        box.scale.y = std::max(0.02, det.size.y);
        box.scale.z = std::max(0.02, det.size.z);
        box.color.r = source == 0 ? 0.0 : 1.0;
        box.color.g = source == 0 ? 0.85 : 0.45;
        box.color.b = source == 0 ? 1.0 : 0.05;
        box.color.a = 0.35;
        box.lifetime = ros::Duration(lifetime_[source]);
        array.markers.push_back(box);
      }
      // 即使无候选也发布空数组；跟踪器才知道这一来源确实发生了漏检。
      detections_[source].publish(output);
      markers_[source].publish(array);
      ROS_DEBUG("%s: %zu points -> %zu detections",
                source == 0 ? "high" : "low", cloud->size(),
                output.detections.size());
    } catch (const std::exception &e) {
      ROS_ERROR_THROTTLE(2, "Cluster: %s", e.what());
    }
  }
  void high(const et3_radar_msgs::CloudWindow::ConstPtr &msg) {
    process(msg, 0);
  }
  void low(const et3_radar_msgs::CloudWindow::ConstPtr &msg) {
    process(msg, 1);
  }

public:
  Cluster() {
    frame_ = et3::str(nh_, "map_frame", "map");
    tolerance_[0] = et3::number(p_, "high_tolerance", 0.25);
    tolerance_[1] = et3::number(p_, "low_tolerance", 0.35);
    minimum_[0] = et3::integer(p_, "high_min_points", 6);
    minimum_[1] = et3::integer(p_, "low_min_points", 6);
    maximum_ = et3::integer(p_, "max_points", 100000);
    et3::require(maximum_ >= minimum_[0] && maximum_ >= minimum_[1],
                 "max_points smaller than min_points");
    lifetime_[0] = et3::number(p_, "high_marker_lifetime", 0.3);
    lifetime_[1] = et3::number(p_, "low_marker_lifetime", 1.5);
    min_size_ = et3::vector3(p_, "min_size", {0.1, 0.08, 0.08});
    max_size_ = et3::vector3(p_, "max_size", {2.0, 1.5, 1.8});
    for (int i = 0; i < 3; ++i)
      et3::require(min_size_[i] >= 0 && max_size_[i] >= min_size_[i],
                   "invalid size limits");
    p_.param("enable_size_filter", size_filter_, true);
    p_.param("enable_ground_filter", height_filter_, true);
    p_.param("min_bottom_height", min_bottom_, -0.15);
    p_.param("max_bottom_height", max_bottom_, 0.5);
    et3::require(std::isfinite(min_bottom_) && std::isfinite(max_bottom_) &&
                     max_bottom_ >= min_bottom_,
                 "invalid ground height limits");
    detections_[0] =
        nh_.advertise<et3_radar_msgs::DetectionArray>("detections/high", 10);
    detections_[1] =
        nh_.advertise<et3_radar_msgs::DetectionArray>("detections/low", 10);
    markers_[0] =
        nh_.advertise<visualization_msgs::MarkerArray>("markers/high", 2);
    markers_[1] =
        nh_.advertise<visualization_msgs::MarkerArray>("markers/low", 2);
    high_ = nh_.subscribe("foreground/high", 3, &Cluster::high, this);
    low_ = nh_.subscribe("foreground/low", 3, &Cluster::low, this);
  }
};
int main(int argc, char **argv) {
  ros::init(argc, argv, "cluster");
  try {
    Cluster node;
    ros::spin();
  } catch (const std::exception &e) {
    ROS_FATAL("%s", e.what());
    return 1;
  }
  return 0;
}
