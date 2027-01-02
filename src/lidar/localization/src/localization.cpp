// 来源：参考 radar_learning 的最远点背景采集，适配 Noetic 地图坐标与静态 TF。
#include <Eigen/Geometry>
#include <deque>
#include <et3_radar/common.hpp>
#include <geometry_msgs/TransformStamped.h>
#include <map>
#include <pcl/io/pcd_io.h>
#include <pcl/registration/gicp.h>
#include <ros/package.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float32.h>
#include <tf2_ros/static_transform_broadcaster.h>

class Localization {
  ros::NodeHandle node_handle_, private_handle_{"~"};
  ros::Subscriber input_subscriber_, external_transform_subscriber_;
  ros::Publisher map_cloud_publisher_, background_publisher_,
      background_ready_publisher_, extrinsics_publisher_, gicp_fitness_publisher_,
      gicp_aligned_publisher_;
  tf2_ros::StaticTransformBroadcaster static_transform_broadcaster_;
  std::string map_frame_, lidar_frame_, mode_, background_source_,
      background_pcd_, expected_publisher_;
  Eigen::Affine3f lidar_to_map_ = Eigen::Affine3f::Identity();
  struct AngularCell {
    pcl::PointXYZ point;
    double range = -1;
  };
  std::map<std::pair<int, int>, AngularCell> background_cells_;
  ros::Time first_background_stamp_, previous_cloud_stamp_;
  double background_duration_seconds_, angular_grid_degrees_,
      background_voxel_size_, min_range_;
  int minimum_background_frames_, background_frame_count_ = 0;
  bool has_extrinsics_ = false, background_ready_ = false;

  // GICP 自动定位参数（对应 T-DT_Radar/src/lidar/localization 的配准流程）。
  std::deque<et3::Cloud::Ptr> gicp_accumulated_clouds_;
  et3::Cloud::Ptr gicp_target_cloud_;
  std::string gicp_map_pcd_;
  std::vector<double> gicp_crop_min_, gicp_crop_max_, gicp_initial_translation_,
      gicp_initial_rpy_deg_;
  int gicp_accumulate_frames_ = 20;
  double gicp_angular_grid_degrees_ = 0.1, gicp_voxel_size_ = 0.1,
         gicp_max_correspondence_distance_ = 1.0,
         gicp_fitness_threshold_ = 0.2;

  void initializeExtrinsics(const geometry_msgs::TransformStamped &transform) {
    const auto &translation = transform.transform.translation;
    const auto &orientation = transform.transform.rotation;
    Eigen::Quaternionf rotation(orientation.w, orientation.x, orientation.y,
                                orientation.z);
    const bool finite_translation = std::isfinite(translation.x) &&
                                    std::isfinite(translation.y) &&
                                    std::isfinite(translation.z);
    const bool valid_rotation =
        rotation.coeffs().allFinite() && rotation.norm() > 1e-6;
    et3::require(finite_translation && valid_rotation,
                 "invalid external transform");

    // 发布与点云变换使用同一份归一化四元数。
    rotation.normalize();
    lidar_to_map_.linear() = rotation.toRotationMatrix();
    lidar_to_map_.translation() << translation.x, translation.y, translation.z;
    geometry_msgs::TransformStamped normalized_transform = transform;
    normalized_transform.transform.rotation.x = rotation.x();
    normalized_transform.transform.rotation.y = rotation.y();
    normalized_transform.transform.rotation.z = rotation.z();
    normalized_transform.transform.rotation.w = rotation.w();
    static_transform_broadcaster_.sendTransform(normalized_transform);
    extrinsics_publisher_.publish(normalized_transform);
    has_extrinsics_ = true;
    ROS_INFO("Transform initialized: %s <- %s", map_frame_.c_str(),
             lidar_frame_.c_str());
  }

  void receiveExternalTransform(
      const geometry_msgs::TransformStamped::ConstPtr &transform) {
    // 场地定位接口：未来配准节点提供 T_map_lidar；本节点只在启动阶段接收一次。
    // 固定雷达运行时禁止悄悄更换外参，否则背景和已有轨迹会落在不同坐标系。
    if (has_extrinsics_)
      return;
    if (transform->header.frame_id != map_frame_ ||
        transform->child_frame_id != lidar_frame_) {
      ROS_ERROR("External transform must be %s <- %s", map_frame_.c_str(),
                lidar_frame_.c_str());
      return;
    }
    try {
      initializeExtrinsics(*transform);
    } catch (const std::exception &error) {
      ROS_ERROR("%s", error.what());
    }
  }
  pcl::PointXYZ transformPointToMap(const pcl::PointXYZ &lidar_point) const {
    const Eigen::Vector3f map_point =
        lidar_to_map_ * lidar_point.getVector3fMap();
    return pcl::PointXYZ(map_point.x(), map_point.y(), map_point.z());
  }

  void collectBackground(const et3::Cloud &input_cloud,
                         const std_msgs::Header &map_header) {
    if (first_background_stamp_.isZero()) {
      first_background_stamp_ = map_header.stamp;
    }
    ++background_frame_count_;

    // 在雷达坐标系按方位角和俯仰角分桶，每桶保留最远点，降低短时遮挡被采入背景的机会。
    constexpr double radians_to_degrees = 180.0 / 3.14159265358979323846;
    for (const auto &point : input_cloud) {
      const double range = point.getVector3fMap().norm();
      if (range < min_range_) {
        continue;
      }
      const double horizontal_range = std::hypot(point.x, point.y);
      const double azimuth_degrees =
          std::atan2(point.y, point.x) * radians_to_degrees;
      const double elevation_degrees =
          std::atan2(point.z, horizontal_range) * radians_to_degrees;
      const auto azimuth_bin =
          static_cast<int>(std::floor(azimuth_degrees / angular_grid_degrees_));
      const auto elevation_bin = static_cast<int>(
          std::floor(elevation_degrees / angular_grid_degrees_));
      auto &cell = background_cells_[{azimuth_bin, elevation_bin}];
      if (range > cell.range) {
        cell.range = range;
        cell.point = point;
      }
    }

    const double elapsed_seconds =
        (map_header.stamp - first_background_stamp_).toSec();
    const bool enough_time = elapsed_seconds >= background_duration_seconds_;
    const bool enough_frames =
        background_frame_count_ >= minimum_background_frames_;
    if (!enough_time || !enough_frames || background_cells_.empty()) {
      return;
    }

    et3::Cloud::Ptr background_cloud(new et3::Cloud);
    for (const auto &entry : background_cells_) {
      background_cloud->push_back(transformPointToMap(entry.second.point));
    }
    background_cloud =
        et3::downsamplePointCloud(background_cloud, background_voxel_size_);
    background_publisher_.publish(
        et3::encodePointCloud(*background_cloud, map_header));
    background_ready_ = true;
    background_cells_.clear();

    std_msgs::Bool ready_message;
    ready_message.data = true;
    background_ready_publisher_.publish(ready_message);
    ROS_INFO("Background frozen: %zu points, %d frames",
             background_cloud->size(), background_frame_count_);
  }

  // map_pcd 模式：直接用场地点云作为静态背景，跳过开机实时采集。
  // 对应 T-DT_Radar/src/lidar/dynamic_cloud 从 config/RM2026.pcd 建 KD-tree 的做法。
  void publishMapBackground() {
    if (background_pcd_.front() != '/') {
      background_pcd_ =
          ros::package::getPath("et3_localization") + "/" + background_pcd_;
    }
    et3::Cloud::Ptr background_cloud(new et3::Cloud);
    if (pcl::io::loadPCDFile<pcl::PointXYZ>(background_pcd_,
                                            *background_cloud) != 0) {
      throw std::runtime_error("cannot load background_pcd: " +
                               background_pcd_);
    }
    et3::require(!background_cloud->empty(),
                 "empty background_pcd: " + background_pcd_);
    background_cloud =
        et3::downsamplePointCloud(background_cloud, background_voxel_size_);
    std_msgs::Header header;
    header.stamp = ros::Time::now();
    header.frame_id = map_frame_;
    background_publisher_.publish(
        et3::encodePointCloud(*background_cloud, header));
    background_ready_ = true;

    std_msgs::Bool ready_message;
    ready_message.data = true;
    background_ready_publisher_.publish(ready_message);
    ROS_INFO("Background from map PCD: %s (%zu points)",
             background_pcd_.c_str(), background_cloud->size());
  }

  // 把最近若干帧在雷达坐标系下按方位/俯仰栅格保留最远点，过滤掉走过的动态目标。
  et3::Cloud::Ptr buildGicpSourceCloud() const {
    constexpr double radians_to_degrees = 180.0 / 3.14159265358979323846;
    std::map<std::pair<int, int>, AngularCell> cells;
    for (const auto &cloud : gicp_accumulated_clouds_) {
      for (const auto &point : *cloud) {
        const double range = point.getVector3fMap().norm();
        if (range < min_range_) continue;
        const double horizontal_range = std::hypot(point.x, point.y);
        const double azimuth_degrees =
            std::atan2(point.y, point.x) * radians_to_degrees;
        const double elevation_degrees =
            std::atan2(point.z, horizontal_range) * radians_to_degrees;
        const auto azimuth_bin = static_cast<int>(
            std::floor(azimuth_degrees / gicp_angular_grid_degrees_));
        const auto elevation_bin = static_cast<int>(
            std::floor(elevation_degrees / gicp_angular_grid_degrees_));
        auto &cell = cells[{azimuth_bin, elevation_bin}];
        if (range > cell.range) {
          cell.range = range;
          cell.point = point;
        }
      }
    }
    et3::Cloud::Ptr source(new et3::Cloud);
    for (const auto &entry : cells) {
      const pcl::PointXYZ &point = entry.second.point;
      const bool inside_crop =
          point.x >= gicp_crop_min_[0] && point.x <= gicp_crop_max_[0] &&
          point.y >= gicp_crop_min_[1] && point.y <= gicp_crop_max_[1] &&
          point.z >= gicp_crop_min_[2] && point.z <= gicp_crop_max_[2];
      if (inside_crop) source->push_back(point);
    }
    return et3::downsamplePointCloud(source, gicp_voxel_size_);
  }

  Eigen::Matrix4f gicpInitialGuess() const {
    constexpr double degrees_to_radians = 3.14159265358979323846 / 180.0;
    Eigen::AngleAxisf roll(gicp_initial_rpy_deg_[0] * degrees_to_radians,
                           Eigen::Vector3f::UnitX());
    Eigen::AngleAxisf pitch(gicp_initial_rpy_deg_[1] * degrees_to_radians,
                            Eigen::Vector3f::UnitY());
    Eigen::AngleAxisf yaw(gicp_initial_rpy_deg_[2] * degrees_to_radians,
                          Eigen::Vector3f::UnitZ());
    Eigen::Matrix4f guess = Eigen::Matrix4f::Identity();
    guess.block<3, 3>(0, 0) = (yaw * pitch * roll).toRotationMatrix();
    guess.block<3, 1>(0, 3) << gicp_initial_translation_[0],
        gicp_initial_translation_[1], gicp_initial_translation_[2];
    return guess;
  }

  void publishGicpResult(double fitness, bool aligned) {
    std_msgs::Float32 fitness_message;
    fitness_message.data = static_cast<float>(fitness);
    gicp_fitness_publisher_.publish(fitness_message);
    if (aligned) {
      std_msgs::Bool aligned_message;
      aligned_message.data = true;
      gicp_aligned_publisher_.publish(aligned_message);
    }
  }

  // 对应 T-DT 的 GICP 配准：积累点云 -> 栅格最远点 -> 裁剪/降采样 -> 配准 -> 发布 TF。
  void collectGicpCloud(const et3::Cloud &input_cloud,
                        const std_msgs::Header &header) {
    if (input_cloud.empty()) return;
    gicp_accumulated_clouds_.emplace_back(new et3::Cloud(input_cloud));
    while (static_cast<int>(gicp_accumulated_clouds_.size()) >
           gicp_accumulate_frames_) {
      gicp_accumulated_clouds_.pop_front();
    }
    if (static_cast<int>(gicp_accumulated_clouds_.size()) <
        gicp_accumulate_frames_) {
      ROS_INFO_THROTTLE(2.0, "GICP: accumulating %zu/%d frames",
                        gicp_accumulated_clouds_.size(),
                        gicp_accumulate_frames_);
      return;
    }

    const auto source_cloud = buildGicpSourceCloud();
    if (source_cloud->size() < 100) {
      ROS_WARN_THROTTLE(2.0, "GICP: too few source points (%zu)",
                        source_cloud->size());
      return;
    }
    pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> gicp;
    gicp.setInputTarget(gicp_target_cloud_);
    gicp.setInputSource(source_cloud);
    gicp.setMaxCorrespondenceDistance(gicp_max_correspondence_distance_);
    gicp.setMaximumIterations(50);
    pcl::PointCloud<pcl::PointXYZ> aligned;
    const auto started = ros::SteadyTime::now();
    gicp.align(aligned, gicpInitialGuess());
    const double align_ms = (ros::SteadyTime::now() - started).toSec() * 1000;
    const double fitness = gicp.getFitnessScore();
    ROS_INFO_THROTTLE(1.0, "[GICP] source=%zu map=%zu fitness=%.4f align=%.2f ms",
                      source_cloud->size(), gicp_target_cloud_->size(), fitness, align_ms);
    publishGicpResult(fitness, false);
    if (!gicp.hasConverged() || !std::isfinite(fitness) ||
        fitness >= gicp_fitness_threshold_) {
      ROS_WARN_THROTTLE(2.0, "GICP not converged or fitness above %.2f",
                        gicp_fitness_threshold_);
      // 清空后重新积累一窗点云再试，避免每个回调都跑一次昂贵的 GICP。
      gicp_accumulated_clouds_.clear();
      return;
    }

    const Eigen::Matrix4f transform = gicp.getFinalTransformation();
    const Eigen::Affine3f affine(transform);
    const Eigen::Quaternionf rotation(affine.linear());
    geometry_msgs::TransformStamped transform_message;
    transform_message.header.stamp = header.stamp;
    transform_message.header.frame_id = map_frame_;
    transform_message.child_frame_id = lidar_frame_;
    transform_message.transform.translation.x = affine.translation().x();
    transform_message.transform.translation.y = affine.translation().y();
    transform_message.transform.translation.z = affine.translation().z();
    transform_message.transform.rotation.x = rotation.x();
    transform_message.transform.rotation.y = rotation.y();
    transform_message.transform.rotation.z = rotation.z();
    transform_message.transform.rotation.w = rotation.w();
    initializeExtrinsics(transform_message);
    publishGicpResult(fitness, true);
    gicp_accumulated_clouds_.clear();
    ROS_INFO("GICP aligned: fitness %.3f, translation %.3f %.3f %.3f",
             fitness, affine.translation().x(), affine.translation().y(),
             affine.translation().z());
  }

  void receiveCloud(const ros::MessageEvent<sensor_msgs::PointCloud2 const> &event) {
    if (!expected_publisher_.empty() && event.getPublisherName() != expected_publisher_) {
      ROS_WARN_THROTTLE(3, "Ignoring point cloud from %s, expected %s",
                        event.getPublisherName().c_str(), expected_publisher_.c_str());
      return;
    }
    const auto message = event.getMessage();
    if (!et3::acceptHeader(message->header, lidar_frame_,
                           previous_cloud_stamp_))
      return;
    try {
      const auto input_cloud = et3::decodePointCloud(*message);
      // ET3 无回波点为零，必须在平移前剔除，否则会在站位形成假点簇。
      auto &points = input_cloud->points;
      points.erase(std::remove_if(points.begin(), points.end(), [this](const auto &p) {
        const double r2 = p.getVector3fMap().squaredNorm();
        return r2 == 0 || r2 < min_range_ * min_range_;
      }), points.end());
      input_cloud->width = points.size();
      if (points.empty()) return;
      if (!has_extrinsics_) {
        if (mode_ == "gicp") {
          collectGicpCloud(*input_cloud, message->header);
        } else {
          ROS_WARN_THROTTLE(3, "Waiting for external T_map_lidar");
        }
        return;
      }
      std_msgs::Header map_header = message->header;
      map_header.frame_id = map_frame_;
      if (!background_ready_ && !input_cloud->empty()) {
        collectBackground(*input_cloud, map_header);
      }

      // 下游点云已经是 map 坐标。静态 TF 同时提供雷达坐标系的位置和朝向。
      et3::Cloud map_cloud;
      map_cloud.reserve(input_cloud->size());
      for (const auto &point : *input_cloud) {
        map_cloud.push_back(transformPointToMap(point));
      }
      map_cloud_publisher_.publish(
          et3::encodePointCloud(map_cloud, map_header));
    } catch (const std::exception &error) {
      ROS_ERROR_THROTTLE(2, "Localization: %s", error.what());
    }
  }

public:
  Localization() {
    map_frame_ = et3::readStringParameter(node_handle_, "map_frame", "map");
    lidar_frame_ =
        et3::readStringParameter(node_handle_, "lidar_frame", "ws_scan");
    et3::require(map_frame_ != lidar_frame_,
                 "map_frame and lidar_frame must differ");
    mode_ = et3::readStringParameter(private_handle_, "mode", "fixed");
    et3::require(mode_ == "fixed" || mode_ == "external" || mode_ == "gicp",
                 "mode must be fixed, external or gicp");
    background_duration_seconds_ =
        et3::readNumberParameter(private_handle_, "background_duration", 4.0);
    angular_grid_degrees_ =
        et3::readNumberParameter(private_handle_, "angular_grid_deg", 0.4);
    et3::require(angular_grid_degrees_ <= 180,
                 "angular_grid_deg must be <=180");
    background_voxel_size_ = et3::readNumberParameter(
        private_handle_, "background_voxel_size", 0.03, 0, true);
    background_source_ = et3::readStringParameter(
        private_handle_, "background_source", "live");
    et3::require(background_source_ == "live" ||
                     background_source_ == "map_pcd",
                 "background_source must be live or map_pcd");
    min_range_ =
        et3::readNumberParameter(node_handle_, "min_range", 0.1, 0, true);
    minimum_background_frames_ =
        et3::readIntegerParameter(private_handle_, "background_min_frames", 5);
    map_cloud_publisher_ =
        node_handle_.advertise<sensor_msgs::PointCloud2>("cloud_map", 2);
    background_publisher_ =
        node_handle_.advertise<sensor_msgs::PointCloud2>("background", 1, true);
    background_ready_publisher_ =
        node_handle_.advertise<std_msgs::Bool>("background_ready", 1, true);
    extrinsics_publisher_ =
        node_handle_.advertise<geometry_msgs::TransformStamped>("extrinsics", 1,
                                                                true);
    gicp_fitness_publisher_ =
        node_handle_.advertise<std_msgs::Float32>("gicp_fitness", 1);
    gicp_aligned_publisher_ =
        node_handle_.advertise<std_msgs::Bool>("gicp_aligned", 1, true);
    std_msgs::Bool ready;
    ready.data = false;
    background_ready_publisher_.publish(ready);
    if (background_source_ == "map_pcd") {
      background_pcd_ = et3::readStringParameter(
          private_handle_, "background_pcd", "config/RM2026.pcd");
      publishMapBackground();
    }
    if (mode_ == "gicp") {
      private_handle_.param<std::string>("gicp_map_pcd", gicp_map_pcd_,
                                          "config/RM2026.pcd");
      et3::require(!gicp_map_pcd_.empty(), "empty parameter: gicp_map_pcd");
      // 相对路径按包目录解析；也可以用绝对路径指定实验室自己的场地点云。
      if (gicp_map_pcd_.front() != '/') {
        gicp_map_pcd_ =
            ros::package::getPath("et3_localization") + "/" + gicp_map_pcd_;
      }
      gicp_accumulate_frames_ =
          et3::readIntegerParameter(private_handle_, "gicp_accumulate_frames",
                                    20, 2);
      gicp_angular_grid_degrees_ = et3::readNumberParameter(
          private_handle_, "gicp_angular_grid_deg", 0.1);
      et3::require(gicp_angular_grid_degrees_ <= 180,
                   "gicp_angular_grid_deg must be <=180");
      gicp_voxel_size_ = et3::readNumberParameter(
          private_handle_, "gicp_voxel_size", 0.1, 0, true);
      gicp_max_correspondence_distance_ = et3::readNumberParameter(
          private_handle_, "gicp_max_correspondence_distance", 1.0);
      gicp_fitness_threshold_ = et3::readNumberParameter(
          private_handle_, "gicp_fitness_threshold", 0.2);
      gicp_crop_min_ = et3::readThreeValueParameter(
          private_handle_, "gicp_crop_min", {-1000, -1000, -1000});
      gicp_crop_max_ = et3::readThreeValueParameter(
          private_handle_, "gicp_crop_max", {1000, 1000, 1000});
      for (int axis = 0; axis < 3; ++axis) {
        et3::require(gicp_crop_min_[axis] <= gicp_crop_max_[axis],
                     "gicp_crop_min must not exceed gicp_crop_max");
      }
      gicp_initial_translation_ = et3::readThreeValueParameter(
          private_handle_, "gicp_initial_translation", {0, 0, 0});
      gicp_initial_rpy_deg_ = et3::readThreeValueParameter(
          private_handle_, "gicp_initial_rpy_deg", {0, 0, 0});
      gicp_target_cloud_.reset(new et3::Cloud);
      if (pcl::io::loadPCDFile<pcl::PointXYZ>(gicp_map_pcd_,
                                              *gicp_target_cloud_) != 0) {
        throw std::runtime_error("cannot load gicp_map_pcd: " + gicp_map_pcd_);
      }
      et3::require(!gicp_target_cloud_->empty(),
                   "empty gicp map: " + gicp_map_pcd_);
      gicp_target_cloud_ =
          et3::downsamplePointCloud(gicp_target_cloud_, gicp_voxel_size_);
      ROS_INFO("GICP map loaded: %s (%zu points)", gicp_map_pcd_.c_str(),
               gicp_target_cloud_->size());
    }
    if (mode_ == "fixed") {
      const auto translation = et3::readThreeValueParameter(
          private_handle_, "translation", {0, 0, 0});
      const auto roll_pitch_yaw_degrees = et3::readThreeValueParameter(
          private_handle_, "rotation_rpy_deg", {0, 0, 0});
      constexpr double degrees_to_radians = 3.14159265358979323846 / 180.0;
      const Eigen::AngleAxisd roll(roll_pitch_yaw_degrees[0] *
                                       degrees_to_radians,
                                   Eigen::Vector3d::UnitX());
      const Eigen::AngleAxisd pitch(roll_pitch_yaw_degrees[1] *
                                        degrees_to_radians,
                                    Eigen::Vector3d::UnitY());
      const Eigen::AngleAxisd yaw(roll_pitch_yaw_degrees[2] *
                                      degrees_to_radians,
                                  Eigen::Vector3d::UnitZ());
      // 雷达点到 map 的变换顺序为 Rz(yaw)·Ry(pitch)·Rx(roll)，再加平移。
      const Eigen::Quaterniond rotation = yaw * pitch * roll;
      geometry_msgs::TransformStamped transform;
      transform.header.frame_id = map_frame_;
      transform.child_frame_id = lidar_frame_;
      transform.header.stamp = ros::Time::now();
      transform.transform.translation.x = translation[0];
      transform.transform.translation.y = translation[1];
      transform.transform.translation.z = translation[2];
      transform.transform.rotation.x = rotation.x();
      transform.transform.rotation.y = rotation.y();
      transform.transform.rotation.z = rotation.z();
      transform.transform.rotation.w = rotation.w();
      initializeExtrinsics(transform);
    } else {
      external_transform_subscriber_ = private_handle_.subscribe(
          "external_transform", 1, &Localization::receiveExternalTransform,
          this);
    }
    private_handle_.param<std::string>("expected_publisher", expected_publisher_, "");
    const auto input_topic = et3::readStringParameter(
        private_handle_, "input_topic", "/ws_points_raw");
    input_subscriber_ = node_handle_.subscribe(
        input_topic, 2, &Localization::receiveCloud, this);
  }
};
int main(int argc, char **argv) {
  ros::init(argc, argv, "localization");
  try {
    Localization node;
    ros::spin();
  } catch (const std::exception &error) {
    ROS_FATAL("%s", error.what());
    return 1;
  }
  return 0;
}
