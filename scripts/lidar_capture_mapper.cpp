// ET3 LiDAR mapping helper (standalone; does not modify the project's nodes).
//
// Subscribes the same raw cloud topic as the project (/ws_points_raw, frame
// ws_scan), aligns each scan to the map built so far with incremental GICP,
// accumulates the transformed points into a voxel map, and only publishes /
// saves voxels that were hit in at least min_hits different frames. Moving
// people produce transient voxels and are dropped, while static surfaces are
// hit repeatedly and survive.
//
// Control (std_msgs):
//   /lidar_capture/enable  Bool   true = integrate scans, false = pause
//   /lidar_capture/reset   Empty  clear map and pose
// Output:
//   /lidar_capture/cloud   PointCloud2 (map frame, display voxel)
//   /lidar_capture/pose    PoseStamped (map <- ws_scan)
//   /lidar_capture/status  String "enabled=... frames=... map=... stable=..."
// Service:
//   /lidar_capture/save    std_srvs/Trigger, writes the stable map to PCD.

#include <algorithm>
#include <cmath>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <limits>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <boost/filesystem.hpp>
#include <boost/make_shared.hpp>
#include <Eigen/Dense>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/gicp.h>
#include <pcl_conversions/pcl_conversions.h>
#include <geometry_msgs/PoseStamped.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Empty.h>
#include <std_msgs/String.h>
#include <std_srvs/Trigger.h>

namespace {

typedef pcl::PointCloud<pcl::PointXYZ> Cloud;
typedef pcl::PointCloud<pcl::PointXYZ>::Ptr CloudPtr;

const int64_t kVoxelBias = 1LL << 20;

uint64_t packVoxel(int64_t x, int64_t y, int64_t z) {
  const uint64_t ux = static_cast<uint64_t>(std::max<int64_t>(-kVoxelBias,
      std::min<int64_t>(kVoxelBias - 1, x)) + kVoxelBias) & 0x1FFFFFull;
  const uint64_t uy = static_cast<uint64_t>(std::max<int64_t>(-kVoxelBias,
      std::min<int64_t>(kVoxelBias - 1, y)) + kVoxelBias) & 0x1FFFFFull;
  const uint64_t uz = static_cast<uint64_t>(std::max<int64_t>(-kVoxelBias,
      std::min<int64_t>(kVoxelBias - 1, z)) + kVoxelBias) & 0x1FFFFFull;
  return (ux << 42) | (uy << 21) | uz;
}

uint64_t voxelKey(float x, float y, float z, double leaf) {
  const double inverse = 1.0 / leaf;
  return packVoxel(static_cast<int64_t>(std::floor(x * inverse)),
                   static_cast<int64_t>(std::floor(y * inverse)),
                   static_cast<int64_t>(std::floor(z * inverse)));
}

CloudPtr downsample(const CloudPtr &input, double leaf) {
  CloudPtr output = boost::make_shared<Cloud>();
  if (!input || input->empty()) {
    return output;
  }
  if (leaf <= 0.0) {
    *output = *input;
    return output;
  }
  pcl::VoxelGrid<pcl::PointXYZ> grid;
  grid.setInputCloud(input);
  grid.setLeafSize(static_cast<float>(leaf), static_cast<float>(leaf),
                   static_cast<float>(leaf));
  grid.filter(*output);
  return output;
}

struct Voxel {
  Eigen::Vector3f point;
  uint32_t hits;
  double first_sec;
  double last_sec;
};

class LidarMapper {
 public:
  LidarMapper(ros::NodeHandle &private_nh) : private_nh_(private_nh) {
    private_nh_.param("input_topic", input_topic_, std::string("/ws_points_raw"));
    private_nh_.param("map_frame", map_frame_, std::string("map"));
    private_nh_.param("enable_topic", enable_topic_, std::string("/lidar_capture/enable"));
    private_nh_.param("reset_topic", reset_topic_, std::string("/lidar_capture/reset"));
    private_nh_.param("cloud_topic", cloud_topic_, std::string("/lidar_capture/cloud"));
    private_nh_.param("pose_topic", pose_topic_, std::string("/lidar_capture/pose"));
    private_nh_.param("status_topic", status_topic_, std::string("/lidar_capture/status"));
    private_nh_.param("save_service", save_service_, std::string("/lidar_capture/save"));
    private_nh_.param("save_dir", save_dir_, std::string("/work/et3_ws/.logs/lidar_capture"));
    private_nh_.param("map_voxel", map_voxel_, 0.06);
    private_nh_.param("match_voxel", match_voxel_, 0.20);
    private_nh_.param("source_voxel", source_voxel_, 0.15);
    private_nh_.param("display_voxel", display_voxel_, 0.10);
    private_nh_.param("min_range", min_range_, 0.5);
    private_nh_.param("max_range", max_range_, 30.0);
    private_nh_.param("min_hits", min_hits_, 3);
    private_nh_.param("min_span_seconds", min_span_seconds_, 1.5);
    private_nh_.param("max_correspondence", max_correspondence_, 0.8);
    private_nh_.param("fitness_threshold", fitness_threshold_, 0.15);
    private_nh_.param("max_step_translation", max_step_translation_, 1.5);
    private_nh_.param("max_step_rotation_deg", max_step_rotation_deg_, 40.0);
    private_nh_.param("max_source_points", max_source_points_, 5000);
    private_nh_.param("max_target_points", max_target_points_, 250000);
    private_nh_.param("gicp_iterations", gicp_iterations_, 30);
    private_nh_.param("publish_period", publish_period_, 0.5);
    private_nh_.param("target_period", target_period_, 0.6);
    private_nh_.param("start_enabled", start_enabled_, false);
    private_nh_.param("carve_enabled", carve_enabled_, false);
    private_nh_.param("carve_margin", carve_margin_, 0.35);
    private_nh_.param("carve_rays", carve_rays_, 2000);
    private_nh_.param("pose_log", pose_log_path_, std::string(""));
    private_nh_.param("calibration_mode", calibration_mode_, false);

    enabled_ = start_enabled_;
    tracking_ = enabled_ ? "init" : "paused";
    map_voxels_.reserve(400000);
    occupied_coarse_.reserve(200000);
    if (!pose_log_path_.empty()) {
      try {
        const boost::filesystem::path parent =
            boost::filesystem::path(pose_log_path_).parent_path();
        if (!parent.empty()) {
          boost::filesystem::create_directories(parent);
        }
      } catch (const std::exception &error) {
        ROS_WARN("cannot create pose log directory: %s", error.what());
      }
      pose_log_stream_.open(pose_log_path_, std::ios::out | std::ios::trunc);
      if (!pose_log_stream_) {
        ROS_WARN("cannot open pose log: %s", pose_log_path_.c_str());
      } else {
        pose_log_stream_ << "# timestamp,x,y,z,qx,qy,qz,qw,host_receive_time,timestamp_source,gicp_fitness\n";
        ROS_INFO("pose log: %s", pose_log_path_.c_str());
      }
    }

    cloud_sub_ = node_handle_.subscribe(input_topic_, 2,
                                        &LidarMapper::cloudCallback, this,
                                        ros::TransportHints().tcpNoDelay());
    enable_sub_ = node_handle_.subscribe(enable_topic_, 2,
                                         &LidarMapper::enableCallback, this);
    reset_sub_ = node_handle_.subscribe(reset_topic_, 2,
                                        &LidarMapper::resetCallback, this);
    map_pub_ = node_handle_.advertise<sensor_msgs::PointCloud2>(cloud_topic_, 1);
    pose_pub_ = node_handle_.advertise<geometry_msgs::PoseStamped>(pose_topic_, 10);
    status_pub_ = node_handle_.advertise<std_msgs::String>(status_topic_, 5);
    save_srv_ = node_handle_.advertiseService(save_service_,
                                              &LidarMapper::saveCallback, this);
    publish_timer_ = node_handle_.createTimer(ros::Duration(publish_period_),
                                              &LidarMapper::publishCallback, this);
    target_timer_ = node_handle_.createTimer(ros::Duration(target_period_),
                                             &LidarMapper::targetCallback, this);
    ROS_INFO("lidar mapper: input=%s map_frame=%s min_hits=%d map_voxel=%.3f",
             input_topic_.c_str(), map_frame_.c_str(), min_hits_, map_voxel_);
    publishStatus();
  }

 private:
  void cloudCallback(const sensor_msgs::PointCloud2::ConstPtr &message) {
    const double received_at = ros::WallTime::now().toSec();
    bool enabled;
    uint64_t reset_stamp;
    Eigen::Matrix4f pose;
    Eigen::Matrix4f prev_pose;
    Eigen::Matrix4f prev_prev_pose;
    bool has_prev;
    bool has_prev_prev;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      enabled = enabled_;
      reset_stamp = reset_seq_;
      pose = pose_;
      prev_pose = prev_pose_;
      prev_prev_pose = prev_prev_pose_;
      has_prev = has_prev_;
      has_prev_prev = has_prev_prev_;
    }
    if (!enabled) {
      return;
    }

    CloudPtr raw = boost::make_shared<Cloud>();
    pcl::fromROSMsg(*message, *raw);
    CloudPtr filtered = boost::make_shared<Cloud>();
    filtered->reserve(raw->size());
    const double min_squared = min_range_ * min_range_;
    const double max_squared = max_range_ * max_range_;
    for (const auto &point : raw->points) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
          !std::isfinite(point.z)) {
        continue;
      }
      const double squared = static_cast<double>(point.x) * point.x +
                             static_cast<double>(point.y) * point.y +
                             static_cast<double>(point.z) * point.z;
      if (squared < min_squared || squared > max_squared) {
        continue;
      }
      filtered->push_back(point);
    }
    if (filtered->size() < 80) {
      return;
    }

    CloudPtr source = downsample(filtered, source_voxel_);
    double leaf = source_voxel_;
    while (source->size() > static_cast<size_t>(max_source_points_) && leaf < 1.0) {
      leaf *= 1.5;
      source = downsample(filtered, leaf);
    }
    if (source->size() < 60) {
      return;
    }

    Eigen::Matrix4f guess = pose;
    if (!calibration_mode_ && has_prev && has_prev_prev) {
      // Constant-velocity prediction in the map frame.
      Eigen::Matrix4f motion = pose * prev_pose.inverse();
      guess = motion * pose;
    }

    CloudPtr target;
    {
      std::lock_guard<std::mutex> lock(target_mutex_);
      target = target_cloud_;
    }

    Eigen::Matrix4f aligned_pose = guess;
    float fitness = -1.0f;
    bool tracking_ok = true;
    bool used_icp = target && target->size() >= 100;
    if (used_icp) {
      pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> gicp;
      gicp.setMaximumIterations(gicp_iterations_);
      gicp.setMaxCorrespondenceDistance(max_correspondence_);
      gicp.setTransformationEpsilon(1e-7);
      gicp.setEuclideanFitnessEpsilon(1e-7);
      gicp.setCorrespondenceRandomness(20);
      gicp.setMaximumOptimizerIterations(20);
      gicp.setInputSource(source);
      gicp.setInputTarget(target);
      Cloud aligned;
      gicp.align(aligned, guess);
      fitness = gicp.getFitnessScore(0.5);
      tracking_ok = gicp.hasConverged() && std::isfinite(fitness) &&
                    fitness <= fitness_threshold_;
      if (tracking_ok) {
        aligned_pose = gicp.getFinalTransformation();
        // Reject implausible jumps (GICP can latch onto a wrong place).
        Eigen::Matrix4f delta = calibration_mode_ ?
            (guess.inverse() * aligned_pose).eval() : (aligned_pose * guess.inverse()).eval();
        const float translation = delta.block<3, 1>(0, 3).norm();
        Eigen::AngleAxisf rotation(delta.block<3, 3>(0, 0));
        const float angle_deg = std::abs(rotation.angle()) * 180.0f / M_PI;
        // During slow hand-eye capture, compare against the last accepted pose.
        // A rejected registration stays out of both the map and the pose log.
        const double translation_limit = calibration_mode_
            ? std::min(max_step_translation_, 0.20) : max_step_translation_;
        const double rotation_limit = calibration_mode_
            ? std::min(max_step_rotation_deg_, 12.0) : max_step_rotation_deg_;
        if (!aligned_pose.allFinite() || translation > translation_limit ||
            angle_deg > rotation_limit) {
          tracking_ok = false;
          if (calibration_mode_) {
            // Side-band feedback for the host camera preview, not a pose sample.
            if (pose_log_stream_.is_open()) {
              pose_log_stream_ << std::fixed << std::setprecision(9)
                               << "# jump," << received_at << ',' << translation << ','
                               << angle_deg << std::endl;
            }
            ROS_WARN_THROTTLE(1.0, "rejecting calibration pose step: %.3f m, %.2f deg",
                              translation, angle_deg);
          }
        }
      }
    } else {
      // Bootstrap: no stable target yet; keep the last pose.
      aligned_pose = pose;
      fitness = -1.0f;
    }

    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (reset_stamp != reset_seq_) {
        return;  // map was cleared while this frame was processed
      }
      if (!tracking_ok) {
        ++failures_;
        last_fitness_ = fitness;
        if (failures_ > 10) {
          tracking_ = "lost";
        } else {
          tracking_ = "slow";
        }
        publishStatusLocked();
        return;
      }
      prev_prev_pose_ = prev_pose_;
      has_prev_prev_ = has_prev_;
      prev_pose_ = pose_;
      has_prev_ = true;
      pose_ = aligned_pose;
      failures_ = 0;
      last_fitness_ = fitness;
      tracking_ = used_icp ? "ok" : "init";
    }

    CloudPtr in_map = boost::make_shared<Cloud>();
    pcl::transformPointCloud(*filtered, *in_map, aligned_pose);
    const double stamp_sec = message->header.stamp.isZero()
                                 ? ros::Time::now().toSec()
                                 : message->header.stamp.toSec();
    integrate(*in_map, stamp_sec);
    const Eigen::Vector3f origin = aligned_pose.block<3, 1>(0, 3);
    carve(*in_map, origin);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      last_scan_map_ = downsample(in_map, source_voxel_);
    }
    bootstrapTarget(*in_map);
    publishPose(message->header.stamp, received_at, fitness, used_icp);
    publishStatus();
  }

  void bootstrapTarget(const Cloud &scan) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (target_built_) {
        return;
      }
    }
    CloudPtr cloud = boost::make_shared<Cloud>(scan);
    CloudPtr target = downsample(cloud, match_voxel_);
    CloudPtr display = downsample(cloud, display_voxel_);
    {
      std::lock_guard<std::mutex> lock(target_mutex_);
      target_cloud_ = target;
      display_cloud_ = display;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    target_built_ = true;
    built_version_ = map_version_;
  }

  bool isStable(const Voxel &voxel) const {
    return voxel.hits >= static_cast<uint32_t>(min_hits_) &&
           (voxel.last_sec - voxel.first_sec) >= min_span_seconds_;
  }

  void integrate(const Cloud &points, double stamp_sec) {
    std::unordered_set<uint64_t> seen;
    seen.reserve(points.size() * 2);
    std::lock_guard<std::mutex> lock(mutex_);
    ++frame_index_;
    const double now = stamp_sec;
    const double coarse_leaf = map_voxel_ * 3.0;
    for (const auto &point : points.points) {
      const uint64_t key = voxelKey(point.x, point.y, point.z, map_voxel_);
      if (!seen.insert(key).second) {
        continue;
      }
      auto found = map_voxels_.find(key);
      if (found == map_voxels_.end()) {
        Voxel voxel;
        voxel.point = Eigen::Vector3f(point.x, point.y, point.z);
        voxel.hits = 1;
        voxel.first_sec = now;
        voxel.last_sec = now;
        map_voxels_.emplace(key, voxel);
        occupied_coarse_.insert(
            voxelKey(point.x, point.y, point.z, coarse_leaf));
        if (isStable(voxel)) {
          ++stable_count_;
        }
      } else {
        const bool was_stable = isStable(found->second);
        ++found->second.hits;
        found->second.last_sec = now;
        if (!was_stable && isStable(found->second)) {
          ++stable_count_;
        }
      }
    }
    ++map_version_;
  }

  // Remove voxels that the current scan proves to be free space. Rays stop a
  // little before their endpoint so surfaces are not carved by themselves; a
  // moving person is removed when later scans pass through their old voxels.
  void carve(const Cloud &scan_map, const Eigen::Vector3f &origin) {
    if (!carve_enabled_ || carve_rays_ < 1) {
      return;
    }
    const double leaf = map_voxel_ * 3.0;
    const double step = leaf * 0.5;
    const size_t stride = std::max<size_t>(
        1, scan_map.size() / static_cast<size_t>(carve_rays_));
    std::unordered_set<uint64_t> to_clear;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (occupied_coarse_.empty()) {
        return;
      }
      for (size_t index = 0; index < scan_map.size(); index += stride) {
        const auto &point = scan_map.points[index];
        Eigen::Vector3f direction(point.x - origin.x(), point.y - origin.y(),
                                  point.z - origin.z());
        const double distance = direction.norm();
        if (distance < carve_margin_ + 0.5) {
          continue;
        }
        direction /= static_cast<float>(distance);
        for (double t = 0.4; t < distance - carve_margin_; t += step) {
          const Eigen::Vector3f sample = origin + direction * static_cast<float>(t);
          const uint64_t key = voxelKey(sample.x(), sample.y(), sample.z(), leaf);
          if (occupied_coarse_.count(key)) {
            to_clear.insert(key);
          }
        }
        if (to_clear.size() > 20000) {
          break;
        }
      }
      if (to_clear.empty()) {
        return;
      }
      size_t removed_fine = 0;
      for (const uint64_t coarse_key : to_clear) {
        occupied_coarse_.erase(coarse_key);
        const int64_t ix =
            static_cast<int64_t>((coarse_key >> 42) & 0x1FFFFF) - kVoxelBias;
        const int64_t iy =
            static_cast<int64_t>((coarse_key >> 21) & 0x1FFFFF) - kVoxelBias;
        const int64_t iz =
            static_cast<int64_t>(coarse_key & 0x1FFFFF) - kVoxelBias;
        for (int dx = 0; dx < 3; ++dx) {
          for (int dy = 0; dy < 3; ++dy) {
            for (int dz = 0; dz < 3; ++dz) {
              const uint64_t fine_key =
                  packVoxel(ix * 3 + dx, iy * 3 + dy, iz * 3 + dz);
              auto found = map_voxels_.find(fine_key);
              if (found != map_voxels_.end()) {
                if (isStable(found->second)) {
                  --stable_count_;
                }
                map_voxels_.erase(found);
                ++removed_fine;
              }
            }
          }
        }
      }
      if (removed_fine > 0) {
        carved_total_ += removed_fine;
        ++map_version_;
      }
    }
  }

  void enableCallback(const std_msgs::Bool::ConstPtr &message) {
    std::lock_guard<std::mutex> lock(mutex_);
    const bool was_enabled = enabled_;
    enabled_ = message->data;
    if (enabled_ && !was_enabled) {
      // Restart motion prediction; keep the map and last pose.
      has_prev_ = false;
      has_prev_prev_ = false;
      failures_ = 0;
      tracking_ = "init";
    } else if (!enabled_) {
      tracking_ = "paused";
    }
    publishStatusLocked();
  }

  void resetCallback(const std_msgs::Empty::ConstPtr &) {
    std::lock_guard<std::mutex> lock(mutex_);
    map_voxels_.clear();
    occupied_coarse_.clear();
    stable_count_ = 0;
    carved_total_ = 0;
    last_scan_map_.reset();
    pose_.setIdentity();
    prev_pose_.setIdentity();
    prev_prev_pose_.setIdentity();
    has_prev_ = false;
    has_prev_prev_ = false;
    failures_ = 0;
    last_fitness_ = -1.0f;
    frame_index_ = 0;
    tracking_ = enabled_ ? "init" : "paused";
    ++reset_seq_;
    ++map_version_;
    target_built_ = false;
    built_version_ = 0;
    {
      std::lock_guard<std::mutex> target_lock(target_mutex_);
      target_cloud_.reset();
      display_cloud_.reset();
    }
    publishStatusLocked();
  }

  void targetCallback(const ros::TimerEvent &) {
    CloudPtr stable = boost::make_shared<Cloud>();
    CloudPtr last_scan;
    uint64_t version = 0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (target_built_ && built_version_ == map_version_) {
        return;
      }
      version = map_version_;
      stable->reserve(stable_count_);
      for (const auto &entry : map_voxels_) {
        if (isStable(entry.second)) {
          stable->push_back(pcl::PointXYZ(entry.second.point.x(),
                                          entry.second.point.y(),
                                          entry.second.point.z()));
        }
      }
      last_scan = last_scan_map_;
    }

    CloudPtr base = stable->size() >= 100 ? stable : last_scan;
    if (!base || base->size() < 50) {
      return;
    }
    CloudPtr target = downsample(base, match_voxel_);
    double leaf = match_voxel_;
    while (target->size() > static_cast<size_t>(max_target_points_) && leaf < 2.0) {
      leaf *= 1.5;
      target = downsample(base, leaf);
    }
    CloudPtr display = downsample(stable, display_voxel_);
    {
      std::lock_guard<std::mutex> lock(target_mutex_);
      target_cloud_ = target;
      display_cloud_ = display;
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      built_version_ = version;
      target_built_ = true;
    }
  }

  void publishCallback(const ros::TimerEvent &) {
    CloudPtr display;
    {
      std::lock_guard<std::mutex> lock(target_mutex_);
      display = display_cloud_;
    }
    if (display) {
      sensor_msgs::PointCloud2 message;
      pcl::toROSMsg(*display, message);
      message.header.stamp = ros::Time::now();
      message.header.frame_id = map_frame_;
      map_pub_.publish(message);
    }
    publishStatus();
  }

  void publishPose(const ros::Time &stamp, double received_at, float fitness, bool used_icp) {
    Eigen::Matrix4f pose;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      pose = pose_;
    }
    geometry_msgs::PoseStamped message;
    message.header.stamp = stamp.isZero() ? ros::Time::now() : stamp;
    message.header.frame_id = map_frame_;
    message.pose.position.x = pose(0, 3);
    message.pose.position.y = pose(1, 3);
    message.pose.position.z = pose(2, 3);
    Eigen::Quaternionf quaternion(pose.block<3, 3>(0, 0));
    quaternion.normalize();
    message.pose.orientation.x = quaternion.x();
    message.pose.orientation.y = quaternion.y();
    message.pose.orientation.z = quaternion.z();
    message.pose.orientation.w = quaternion.w();
    pose_pub_.publish(message);

    if (pose_log_stream_.is_open() && (!calibration_mode_ || used_icp)) {
      const double source_stamp = stamp.toSec();
      const bool usable_stamp = !stamp.isZero() && std::abs(received_at - source_stamp) <= 5.0;
      if (calibration_mode_ && !usable_stamp) {
        ROS_WARN_THROTTLE(5.0, "cloud timestamp is not in host wall time; using callback receipt");
      }
      pose_log_stream_ << std::fixed << std::setprecision(9)
                       << (usable_stamp ? source_stamp : received_at) << ','
                       << pose(0, 3) << ',' << pose(1, 3) << ',' << pose(2, 3) << ','
                       << quaternion.x() << ',' << quaternion.y() << ','
                       << quaternion.z() << ',' << quaternion.w() << ',' << received_at << ','
                       << (usable_stamp ? "cloud_header" : "host_receive") << ','
                       << fitness << std::endl;
    }
  }

  void publishStatus() {
    std::lock_guard<std::mutex> lock(mutex_);
    publishStatusLocked();
  }

  void publishStatusLocked() {
    std::ostringstream stream;
    stream << "enabled=" << (enabled_ ? 1 : 0)
           << " frames=" << frame_index_
           << " map=" << map_voxels_.size()
           << " stable=" << stable_count_
           << " carved=" << carved_total_
           << " min_hits=" << min_hits_
           << " min_span=" << std::fixed << std::setprecision(1) << min_span_seconds_
           << " fitness=" << std::fixed << std::setprecision(4) << last_fitness_
           << " tracking=" << tracking_;
    std_msgs::String message;
    message.data = stream.str();
    status_pub_.publish(message);
  }

  bool saveCallback(std_srvs::Trigger::Request &, std_srvs::Trigger::Response &response) {
    Cloud cloud;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      cloud.reserve(stable_count_);
      for (const auto &entry : map_voxels_) {
        if (isStable(entry.second)) {
          cloud.push_back(pcl::PointXYZ(entry.second.point.x(),
                                        entry.second.point.y(),
                                        entry.second.point.z()));
        }
      }
    }
    if (cloud.empty()) {
      response.success = false;
      response.message = "map is empty";
      return true;
    }
    try {
      boost::filesystem::create_directories(save_dir_);
    } catch (const std::exception &error) {
      response.success = false;
      response.message = std::string("cannot create save dir: ") + error.what();
      return true;
    }
    std::time_t now = std::time(nullptr);
    std::tm local_time;
    localtime_r(&now, &local_time);
    char stamp[32];
    std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", &local_time);
    std::string path = save_dir_ + "/lidar_map_" + stamp + ".pcd";
    int suffix = 1;
    while (boost::filesystem::exists(path)) {
      std::ostringstream candidate;
      candidate << save_dir_ << "/lidar_map_" << stamp << "_" << suffix << ".pcd";
      path = candidate.str();
      ++suffix;
    }
    if (pcl::io::savePCDFileBinary(path, cloud) != 0) {
      response.success = false;
      response.message = "failed to write " + path;
      return true;
    }
    ROS_INFO("saved %zu stable points to %s", cloud.size(), path.c_str());
    response.success = true;
    response.message = path;
    return true;
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_nh_;
  std::string input_topic_;
  std::string map_frame_;
  std::string enable_topic_;
  std::string reset_topic_;
  std::string cloud_topic_;
  std::string pose_topic_;
  std::string status_topic_;
  std::string save_service_;
  std::string save_dir_;
  double map_voxel_;
  double match_voxel_;
  double source_voxel_;
  double display_voxel_;
  double min_range_;
  double max_range_;
  int min_hits_;
  double min_span_seconds_;
  double max_correspondence_;
  double fitness_threshold_;
  double max_step_translation_;
  double max_step_rotation_deg_;
  int max_source_points_;
  int max_target_points_;
  int gicp_iterations_;
  double publish_period_;
  double target_period_;
  bool start_enabled_;
  bool calibration_mode_;
  bool carve_enabled_;
  double carve_margin_;
  int carve_rays_;

  ros::Subscriber cloud_sub_;
  ros::Subscriber enable_sub_;
  ros::Subscriber reset_sub_;
  ros::Publisher map_pub_;
  ros::Publisher pose_pub_;
  ros::Publisher status_pub_;
  ros::ServiceServer save_srv_;
  ros::Timer publish_timer_;
  ros::Timer target_timer_;

  std::mutex mutex_;
  std::mutex target_mutex_;
  std::unordered_map<uint64_t, Voxel> map_voxels_;
  std::unordered_set<uint64_t> occupied_coarse_;
  size_t stable_count_ = 0;
  uint64_t carved_total_ = 0;
  uint64_t map_version_ = 0;
  uint64_t built_version_ = 0;
  bool target_built_ = false;
  CloudPtr target_cloud_;
  CloudPtr display_cloud_;
  CloudPtr last_scan_map_;
  bool enabled_ = false;
  bool has_prev_ = false;
  bool has_prev_prev_ = false;
  Eigen::Matrix4f pose_ = Eigen::Matrix4f::Identity();
  Eigen::Matrix4f prev_pose_ = Eigen::Matrix4f::Identity();
  Eigen::Matrix4f prev_prev_pose_ = Eigen::Matrix4f::Identity();
  uint32_t frame_index_ = 0;
  int failures_ = 0;
  float last_fitness_ = -1.0f;
  uint64_t reset_seq_ = 0;
  std::string tracking_ = "paused";
  std::string pose_log_path_;
  std::ofstream pose_log_stream_;
};

}  // namespace

int main(int argc, char **argv) {
  ros::init(argc, argv, "lidar_capture_mapper");
  ros::NodeHandle node_handle;
  ros::NodeHandle private_nh("~");
  LidarMapper mapper(private_nh);
  ros::AsyncSpinner spinner(3);
  spinner.start();
  ros::waitForShutdown();
  return 0;
}
