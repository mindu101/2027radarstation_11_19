#include <Eigen/Geometry>
#include <et3_radar/common.hpp>
#include <geometry_msgs/TransformStamped.h>
#include <map>
#include <std_msgs/Bool.h>
#include <tf2_ros/static_transform_broadcaster.h>

class Localization {
  ros::NodeHandle nh_, p_{"~"};
  ros::Subscriber input_, external_;
  ros::Publisher cloud_pub_, background_pub_, ready_pub_, extrinsics_pub_;
  tf2_ros::StaticTransformBroadcaster broadcaster_;
  std::string map_frame_, lidar_frame_, mode_;
  Eigen::Affine3f transform_ = Eigen::Affine3f::Identity();
  struct Cell {
    pcl::PointXYZ point;
    double range = -1;
  };
  std::map<std::pair<int, int>, Cell> cells_;
  ros::Time first_, previous_;
  double duration_, angle_, leaf_, min_range_;
  int min_frames_, frames_ = 0;
  bool calibrated_ = false, ready_ = false;

  void setTransform(const geometry_msgs::TransformStamped &tf) {
    const auto &t = tf.transform.translation;
    const auto &q = tf.transform.rotation;
    Eigen::Quaternionf rotation(q.w, q.x, q.y, q.z);
    et3::require(std::isfinite(t.x) && std::isfinite(t.y) &&
                     std::isfinite(t.z) && rotation.coeffs().allFinite() &&
                     rotation.norm() > 1e-6,
                 "invalid external transform");
    rotation.normalize();
    transform_.linear() = rotation.toRotationMatrix();
    transform_.translation() << t.x, t.y, t.z;
    geometry_msgs::TransformStamped out = tf;
    out.transform.rotation.x = rotation.x();
    out.transform.rotation.y = rotation.y();
    out.transform.rotation.z = rotation.z();
    out.transform.rotation.w = rotation.w();
    broadcaster_.sendTransform(out);
    extrinsics_pub_.publish(out);
    calibrated_ = true;
    ROS_INFO("Fixed transform initialized: %s <- %s", map_frame_.c_str(),
             lidar_frame_.c_str());
  }
  void external(const geometry_msgs::TransformStamped::ConstPtr &tf) {
    // 场地定位接口：未来配准节点提供 T_map_lidar；本节点只在启动阶段接收一次。
    // 固定雷达运行时禁止悄悄更换外参，否则背景和已有轨迹会落在不同坐标系。
    if (calibrated_)
      return;
    if (tf->header.frame_id != map_frame_ ||
        tf->child_frame_id != lidar_frame_) {
      ROS_ERROR("External transform must be %s <- %s", map_frame_.c_str(),
                lidar_frame_.c_str());
      return;
    }
    try {
      setTransform(*tf);
    } catch (const std::exception &e) {
      ROS_ERROR("%s", e.what());
    }
  }
  pcl::PointXYZ mapPoint(const pcl::PointXYZ &p) const {
    Eigen::Vector3f v = transform_ * p.getVector3fMap();
    return pcl::PointXYZ(v.x(), v.y(), v.z());
  }
  void cloud(const sensor_msgs::PointCloud2::ConstPtr &msg) {
    if (!calibrated_) {
      ROS_WARN_THROTTLE(3, "Waiting for external T_map_lidar");
      return;
    }
    if (!et3::fresh(msg->header, lidar_frame_, previous_))
      return;
    try {
      auto input = et3::decode(*msg);
      std_msgs::Header header = msg->header;
      header.frame_id = map_frame_;
      if (!ready_ && !input->empty()) {
        if (first_.isZero())
          first_ = header.stamp;
        ++frames_;
        // 在雷达原点下按方位角/俯仰角分桶，每桶保留采集期间最远点。
        // 这能降低短时遮挡进入背景的机会，但不能消除一直静止的机器人。
        constexpr double rad_to_deg = 180.0 / 3.14159265358979323846;
        for (const auto &pt : *input) {
          double range = pt.getVector3fMap().norm();
          if (range < min_range_)
            continue;
          double az = std::atan2(pt.y, pt.x) * rad_to_deg;
          double el = std::atan2(pt.z, std::hypot(pt.x, pt.y)) * rad_to_deg;
          auto &cell = cells_[{static_cast<int>(std::floor(az / angle_)),
                               static_cast<int>(std::floor(el / angle_))}];
          if (range > cell.range) {
            cell.range = range;
            cell.point = pt;
          }
        }
        if ((header.stamp - first_).toSec() >= duration_ &&
            frames_ >= min_frames_ && !cells_.empty()) {
          et3::Cloud::Ptr background(new et3::Cloud);
          for (const auto &entry : cells_)
            background->push_back(mapPoint(entry.second.point));
          background = et3::voxel(background, leaf_);
          background_pub_.publish(et3::encode(*background, header));
          ready_ = true;
          cells_.clear();
          std_msgs::Bool ready;
          ready.data = true;
          ready_pub_.publish(ready);
          ROS_INFO("Background frozen: %zu points, %d frames",
                   background->size(), frames_);
        }
      }
      // p_map = Rz(yaw) Ry(pitch) Rx(roll) p_lidar + t_map_lidar。
      // TF 的父为 map，子为 lidar；发布的点云已经变换，后级不能再次乘外参。
      et3::Cloud output;
      output.reserve(input->size());
      for (const auto &pt : *input)
        output.push_back(mapPoint(pt));
      cloud_pub_.publish(et3::encode(output, header));
    } catch (const std::exception &e) {
      ROS_ERROR_THROTTLE(2, "Localization: %s", e.what());
    }
  }

public:
  Localization() {
    map_frame_ = et3::str(nh_, "map_frame", "map");
    lidar_frame_ = et3::str(nh_, "lidar_frame", "ws_scan");
    et3::require(map_frame_ != lidar_frame_,
                 "map_frame and lidar_frame must differ");
    mode_ = et3::str(p_, "mode", "fixed");
    et3::require(mode_ == "fixed" || mode_ == "external",
                 "mode must be fixed or external");
    duration_ = et3::number(p_, "background_duration", 4.0);
    angle_ = et3::number(p_, "angular_grid_deg", 0.4);
    et3::require(angle_ <= 180, "angular_grid_deg must be <=180");
    leaf_ = et3::number(p_, "background_voxel_size", 0.03, 0, true);
    min_range_ = et3::number(nh_, "min_range", 0.1, 0, true);
    min_frames_ = et3::integer(p_, "background_min_frames", 5);
    cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("cloud_map", 2);
    background_pub_ =
        nh_.advertise<sensor_msgs::PointCloud2>("background", 1, true);
    ready_pub_ = nh_.advertise<std_msgs::Bool>("background_ready", 1, true);
    extrinsics_pub_ =
        nh_.advertise<geometry_msgs::TransformStamped>("extrinsics", 1, true);
    std_msgs::Bool ready;
    ready.data = false;
    ready_pub_.publish(ready);
    if (mode_ == "fixed") {
      const auto t = et3::vector3(p_, "translation", {0, 0, 0});
      const auto r = et3::vector3(p_, "rotation_rpy_deg", {0, 0, 0});
      constexpr double d = 3.14159265358979323846 / 180.0;
      Eigen::Quaterniond q =
          Eigen::AngleAxisd(r[2] * d, Eigen::Vector3d::UnitZ()) *
          Eigen::AngleAxisd(r[1] * d, Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(r[0] * d, Eigen::Vector3d::UnitX());
      geometry_msgs::TransformStamped tf;
      tf.header.frame_id = map_frame_;
      tf.child_frame_id = lidar_frame_;
      tf.header.stamp = ros::Time::now();
      tf.transform.translation.x = t[0];
      tf.transform.translation.y = t[1];
      tf.transform.translation.z = t[2];
      tf.transform.rotation.x = q.x();
      tf.transform.rotation.y = q.y();
      tf.transform.rotation.z = q.z();
      tf.transform.rotation.w = q.w();
      setTransform(tf);
    } else
      external_ =
          p_.subscribe("external_transform", 1, &Localization::external, this);
    input_ = nh_.subscribe(et3::str(p_, "input_topic", "/ws_points_raw"), 2,
                           &Localization::cloud, this);
  }
};
int main(int argc, char **argv) {
  ros::init(argc, argv, "localization");
  try {
    Localization node;
    ros::spin();
  } catch (const std::exception &e) {
    ROS_FATAL("%s", e.what());
    return 1;
  }
  return 0;
}
