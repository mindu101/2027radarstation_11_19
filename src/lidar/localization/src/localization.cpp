// 来源：参考 radar_learning 的最远点背景采集，适配 Noetic 地图坐标与静态 TF。
#include <Eigen/Geometry>
#include <et3_radar/common.hpp>
#include <geometry_msgs/TransformStamped.h>
#include <map>
#include <std_msgs/Bool.h>
#include <tf2_ros/static_transform_broadcaster.h>

class Localization {
  ros::NodeHandle node_handle_, private_handle_{"~"};
  ros::Subscriber input_subscriber_, external_transform_subscriber_;
  ros::Publisher map_cloud_publisher_, background_publisher_,
      background_ready_publisher_, extrinsics_publisher_;
  tf2_ros::StaticTransformBroadcaster static_transform_broadcaster_;
  std::string map_frame_, lidar_frame_, mode_;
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
    ROS_INFO("Fixed transform initialized: %s <- %s", map_frame_.c_str(),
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

  void receiveCloud(const sensor_msgs::PointCloud2::ConstPtr &message) {
    if (!has_extrinsics_) {
      ROS_WARN_THROTTLE(3, "Waiting for external T_map_lidar");
      return;
    }
    if (!et3::acceptHeader(message->header, lidar_frame_,
                           previous_cloud_stamp_))
      return;
    try {
      const auto input_cloud = et3::decodePointCloud(*message);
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
    et3::require(mode_ == "fixed" || mode_ == "external",
                 "mode must be fixed or external");
    background_duration_seconds_ =
        et3::readNumberParameter(private_handle_, "background_duration", 4.0);
    angular_grid_degrees_ =
        et3::readNumberParameter(private_handle_, "angular_grid_deg", 0.4);
    et3::require(angular_grid_degrees_ <= 180,
                 "angular_grid_deg must be <=180");
    background_voxel_size_ = et3::readNumberParameter(
        private_handle_, "background_voxel_size", 0.03, 0, true);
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
    std_msgs::Bool ready;
    ready.data = false;
    background_ready_publisher_.publish(ready);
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
