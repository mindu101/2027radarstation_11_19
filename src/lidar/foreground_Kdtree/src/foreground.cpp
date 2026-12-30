// 来源：参考 T-DT 的背景 KD-tree 差分，本工程增加双频窗口与逐点时间。
#include <algorithm>
#include <deque>
#include <et3_radar/common.hpp>
#include <et3_radar_msgs/CloudWindow.h>
#include <geometry_msgs/TransformStamped.h>
#include <map>
#include <pcl/kdtree/kdtree_flann.h>
#include <tuple>

class Foreground
{
  ros::NodeHandle node_handle_, private_handle_{"~"};
  ros::Subscriber cloud_subscriber_, background_subscriber_,
      extrinsics_subscriber_;
  // CloudWindow 供聚类使用，普通 PointCloud2 供 RViz 直接显示。
  ros::Publisher high_window_publisher_, low_window_publisher_;
  ros::Publisher high_cloud_publisher_, low_cloud_publisher_;

  pcl::KdTreeFLANN<pcl::PointXYZ> background_tree_;
  et3::Cloud::Ptr background_cloud_;
  Eigen::Vector3f lidar_origin_in_map_ = Eigen::Vector3f::Zero();
  bool has_lidar_origin_ = false;
  std::string map_frame_;
  double min_range_;
  double background_distance_;
  double far_distance_threshold_;
  double accumulation_window_seconds_;
  double accumulated_frequency_hz_;
  double single_frame_voxel_size_;
  double accumulated_voxel_size_;
  int max_accumulated_frames_;
  ros::Time previous_cloud_stamp_, next_low_publish_stamp_;

  struct FarFrame
  {
    ros::Time stamp;
    et3::Cloud::Ptr cloud;
  };
  std::deque<FarFrame> far_frames_; // 队首为最早采集的帧。

  // 允许纳秒级时间误差，避免浮点转换让窗口或发布节拍错过边界。
  static constexpr double kTimestampToleranceSeconds = 1e-8;

  void
  receiveExtrinsics(const geometry_msgs::TransformStamped::ConstPtr &message)
  {
    if (message->header.frame_id != map_frame_)
    {
      return;
    }
    const auto &translation = message->transform.translation;
    lidar_origin_in_map_ << translation.x, translation.y, translation.z;
    has_lidar_origin_ = lidar_origin_in_map_.allFinite();
  }

  void receiveBackground(const sensor_msgs::PointCloud2::ConstPtr &message)
  {
    if (message->header.frame_id != map_frame_)
    {
      ROS_ERROR("Background frame mismatch");
      return;
    }
    try
    {
      auto received_cloud = et3::decodePointCloud(*message);
      if (received_cloud->empty())
      {
        return;
      }
      background_cloud_ = received_cloud;
      background_tree_.setInputCloud(background_cloud_);
      // 新背景不能和按旧背景剔除出来的前景混用。
      far_frames_.clear();
      next_low_publish_stamp_ = ros::Time();
      ROS_INFO("Background KD-tree ready: %zu points",
               background_cloud_->size());
    }
    catch (const std::exception &error)
    {
      ROS_ERROR("%s", error.what());
    }
  }

  double distanceFromLidar(const pcl::PointXYZ &point) const
  {
    // 输入点已在 map 坐标系，必须减去雷达在 map 下的原点才能测距。
    const Eigen::Vector3f offset =
        point.getVector3fMap() - lidar_origin_in_map_;
    return offset.norm();
  }

  et3::Cloud::Ptr extractForeground(const et3::Cloud &input_cloud)
  {
    et3::Cloud::Ptr foreground_cloud(new et3::Cloud);
    std::vector<int> nearest_point_index(1);
    std::vector<float> nearest_squared_distance(1);
    const double squared_background_threshold =
        background_distance_ * background_distance_;
    for (const auto &point : input_cloud)
    {
      if (distanceFromLidar(point) < min_range_)
      {
        continue;
      }

      // KD-tree 返回平方距离，和平方阈值比较以避免逐点开方。
      const int neighbors_found = background_tree_.nearestKSearch(
          point, 1, nearest_point_index, nearest_squared_distance);
      if (neighbors_found == 0 ||
          nearest_squared_distance[0] > squared_background_threshold)
      {
        foreground_cloud->push_back(point);
      }
    }
    return et3::downsamplePointCloud(foreground_cloud,
                                     single_frame_voxel_size_);
  }

  void collectFarFrame(const et3::Cloud &foreground_cloud, ros::Time stamp)
  {
    et3::Cloud::Ptr far_cloud(new et3::Cloud);
    for (const auto &point : foreground_cloud)
    {
      const double range = distanceFromLidar(point);
      if (range > far_distance_threshold_)
      {
        far_cloud->push_back(point);
      }
    }
    // 空前景帧也要推进窗口，避免远处目标离开后旧点一直被重复发布。
    far_frames_.push_back({stamp, far_cloud});
    while (!far_frames_.empty())
    {
      const double oldest_frame_age =
          (stamp - far_frames_.front().stamp).toSec();
      if (oldest_frame_age <
          accumulation_window_seconds_ - kTimestampToleranceSeconds)
      {
        break;
      }
      far_frames_.pop_front();
    }
    while (static_cast<int>(far_frames_.size()) > max_accumulated_frames_)
    {
      far_frames_.pop_front();
      ROS_WARN_THROTTLE(
          2, "Accumulation frame cap reached; shorten window or increase cap");
    }
  }

  void publishAccumulatedCloud(const std_msgs::Header &header)
  {
    et3::Cloud combined_cloud;
    et3_radar_msgs::CloudWindow accumulated_window;
    if (accumulated_voxel_size_ > 0)
    {
      using VoxelIndex = std::tuple<int, int, int>;
      struct TimedPoint
      {
        pcl::PointXYZ point;
        ros::Time stamp;
      };
      std::map<VoxelIndex, TimedPoint> latest_point_by_voxel;
      // 按采集时间由旧到新遍历，同格保留最新原始点和时间戳。
      // 直接求体素重心会失去点的采集来源，使重叠窗口难以判定是否重复命中。
      for (const auto &far_frame : far_frames_)
      {
        for (const auto &point : *far_frame.cloud)
        {
          const auto voxel_x =
              static_cast<int>(std::floor(point.x / accumulated_voxel_size_));
          const auto voxel_y =
              static_cast<int>(std::floor(point.y / accumulated_voxel_size_));
          const auto voxel_z =
              static_cast<int>(std::floor(point.z / accumulated_voxel_size_));
          const VoxelIndex voxel_index{voxel_x, voxel_y, voxel_z};
          latest_point_by_voxel[voxel_index] = {point, far_frame.stamp};
        }
      }
      for (const auto &entry : latest_point_by_voxel)
      {
        const auto &timed_point = entry.second;
        combined_cloud.push_back(timed_point.point);
        accumulated_window.point_stamps.push_back(timed_point.stamp);
      }
    }
    else
    {
      for (const auto &far_frame : far_frames_)
      {
        for (const auto &point : *far_frame.cloud)
        {
          combined_cloud.push_back(point);
          accumulated_window.point_stamps.push_back(far_frame.stamp);
        }
      }
    }

    accumulated_window.cloud = et3::encodePointCloud(combined_cloud, header);
    accumulated_window.window_start =
        far_frames_.empty() ? header.stamp : far_frames_.front().stamp;
    accumulated_window.frame_count = far_frames_.size();
    low_window_publisher_.publish(accumulated_window);
    low_cloud_publisher_.publish(accumulated_window.cloud);
  }

  void receiveCloud(const sensor_msgs::PointCloud2::ConstPtr &message)
  {
    if (!background_cloud_ || !has_lidar_origin_)
    {
      return;
    }
    const auto &header = message->header;
    if (!et3::acceptHeader(header, map_frame_, previous_cloud_stamp_))
    {
      return;
    }

    try
    {
      const auto input_cloud = et3::decodePointCloud(*message);
      const auto started = ros::SteadyTime::now();
      const auto foreground_cloud = extractForeground(*input_cloud);
      const double elapsed_ms = (ros::SteadyTime::now() - started).toSec() * 1000;
      ROS_INFO_THROTTLE(1.0, "[LiDAR] valid=%zu foreground=%zu filter=%.2f ms",
                        input_cloud->size(), foreground_cloud->size(), elapsed_ms);
      et3_radar_msgs::CloudWindow single_frame_window;
      single_frame_window.cloud =
          et3::encodePointCloud(*foreground_cloud, header);
      single_frame_window.window_start = header.stamp;
      single_frame_window.frame_count = 1;
      high_window_publisher_.publish(single_frame_window);
      high_cloud_publisher_.publish(single_frame_window.cloud);

      collectFarFrame(*foreground_cloud, header.stamp);
      const bool first_low_publication = next_low_publish_stamp_.isZero();
      const double seconds_past_schedule =
          first_low_publication
              ? 0.0
              : (header.stamp - next_low_publish_stamp_).toSec();
      if (!first_low_publication &&
          seconds_past_schedule < -kTimestampToleranceSeconds)
      {
        return;
      }

      publishAccumulatedCloud(header);
      if (first_low_publication)
      {
        const double period_seconds = 1.0 / accumulated_frequency_hz_;
        next_low_publish_stamp_ = header.stamp + ros::Duration(period_seconds);
      }
      else
      {
        // 以原计划时间为基准推进周期。10Hz 输入、3Hz 输出时，间隔约为
        // 0.4 / 0.3 / 0.3 秒交替，避免每次从当前帧重计导致降至 2.5Hz。
        const double elapsed_periods =
            std::max(0.0, seconds_past_schedule) * accumulated_frequency_hz_;
        const double periods_to_advance =
            std::floor(elapsed_periods + kTimestampToleranceSeconds) + 1;
        next_low_publish_stamp_ +=
            ros::Duration(periods_to_advance / accumulated_frequency_hz_);
      }
    }
    catch (const std::exception &error)
    {
      ROS_ERROR_THROTTLE(2, "Foreground: %s", error.what());
    }
  }

public:
  Foreground()
  {
    map_frame_ = et3::readStringParameter(node_handle_, "map_frame", "map");
    min_range_ =
        et3::readNumberParameter(node_handle_, "min_range", 0.1, 0, true);
    background_distance_ =
        et3::readNumberParameter(private_handle_, "background_distance", 0.18);
    far_distance_threshold_ = et3::readNumberParameter(
        private_handle_, "far_distance_threshold", 8.0);
    et3::require(far_distance_threshold_ > min_range_,
                 "far threshold must exceed min_range");
    accumulation_window_seconds_ = et3::readNumberParameter(
        private_handle_, "accumulation_window_sec", 0.6);
    accumulated_frequency_hz_ =
        et3::readNumberParameter(private_handle_, "accumulated_hz", 2.0);
    et3::require(accumulated_frequency_hz_ >= 1 &&
                     accumulated_frequency_hz_ <= 5,
                 "accumulated_hz must be in [1,5]");
    single_frame_voxel_size_ =
        et3::readNumberParameter(private_handle_, "voxel_size", 0.03, 0, true);
    accumulated_voxel_size_ = et3::readNumberParameter(
        private_handle_, "accumulated_voxel_size", 0.03, 0, true);
    max_accumulated_frames_ = et3::readIntegerParameter(
        private_handle_, "max_accumulated_frames", 100);

    high_window_publisher_ =
        node_handle_.advertise<et3_radar_msgs::CloudWindow>("foreground/high",
                                                            3);
    low_window_publisher_ = node_handle_.advertise<et3_radar_msgs::CloudWindow>(
        "foreground/low", 3);
    high_cloud_publisher_ = node_handle_.advertise<sensor_msgs::PointCloud2>(
        "foreground/high_cloud", 2);
    low_cloud_publisher_ = node_handle_.advertise<sensor_msgs::PointCloud2>(
        "foreground/low_cloud", 2);

    extrinsics_subscriber_ = node_handle_.subscribe(
        "extrinsics", 1, &Foreground::receiveExtrinsics, this);
    background_subscriber_ = node_handle_.subscribe(
        "background", 1, &Foreground::receiveBackground, this);
    cloud_subscriber_ =
        node_handle_.subscribe("cloud_map", 3, &Foreground::receiveCloud, this);
  }
};

int main(int argc, char **argv)
{
  ros::init(argc, argv, "foreground_Kdtree");
  try
  {
    Foreground node;
    ros::spin();
  }
  catch (const std::exception &error)
  {
    ROS_FATAL("%s", error.what());
    return 1;
  }
  return 0;
}
