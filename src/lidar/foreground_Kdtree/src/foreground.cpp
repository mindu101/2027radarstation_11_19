#include <deque>
#include <et3_radar/common.hpp>
#include <et3_radar_msgs/CloudWindow.h>
#include <geometry_msgs/TransformStamped.h>
#include <map>
#include <pcl/kdtree/kdtree_flann.h>
#include <tuple>

class Foreground {
  ros::NodeHandle nh_, p_{"~"};
  ros::Subscriber cloud_sub_, background_sub_, tf_sub_;
  ros::Publisher high_pub_, low_pub_, high_view_, low_view_;
  pcl::KdTreeFLANN<pcl::PointXYZ> tree_;
  et3::Cloud::Ptr background_;
  Eigen::Vector3f origin_ = Eigen::Vector3f::Zero();
  bool have_tf_ = false;
  std::string frame_;
  double min_range_, background_distance_, far_distance_, window_, hz_, leaf_,
      low_leaf_;
  int max_frames_;
  ros::Time previous_, next_low_;
  struct Frame {
    ros::Time stamp;
    et3::Cloud::Ptr cloud;
  };
  std::deque<Frame> frames_;
  void transform(const geometry_msgs::TransformStamped::ConstPtr &msg) {
    if (msg->header.frame_id != frame_)
      return;
    const auto &t = msg->transform.translation;
    origin_ << t.x, t.y, t.z;
    have_tf_ = origin_.allFinite();
  }
  void background(const sensor_msgs::PointCloud2::ConstPtr &msg) {
    if (msg->header.frame_id != frame_) {
      ROS_ERROR("Background frame mismatch");
      return;
    }
    try {
      auto cloud = et3::decode(*msg);
      if (cloud->empty())
        return;
      background_ = cloud;
      tree_.setInputCloud(background_);
      frames_.clear();
      next_low_ = ros::Time();
      ROS_INFO("Background KD-tree ready: %zu points", background_->size());
    } catch (const std::exception &e) {
      ROS_ERROR("%s", e.what());
    }
  }
  void cloud(const sensor_msgs::PointCloud2::ConstPtr &msg) {
    if (!background_ || !have_tf_)
      return;
    if (!et3::fresh(msg->header, frame_, previous_))
      return;
    try {
      auto input = et3::decode(*msg);
      et3::Cloud::Ptr foreground(new et3::Cloud);
      std::vector<int> index(1);
      std::vector<float> distance2(1);
      for (const auto &pt : *input) {
        // 点已在 map 下，雷达到点的距离必须减去雷达在 map 下的位置，不能直接
        // norm(p_map)。
        const double range = (pt.getVector3fMap() - origin_).norm();
        if (range < min_range_)
          continue;
        // PCL nearestKSearch 返回平方距离；阈值（米）也需平方后比较。
        if (tree_.nearestKSearch(pt, 1, index, distance2) == 0 ||
            distance2[0] > background_distance_ * background_distance_)
          foreground->push_back(pt);
      }
      foreground = et3::voxel(foreground, leaf_);
      et3_radar_msgs::CloudWindow high;
      high.cloud = et3::encode(*foreground, msg->header);
      high.window_start = msg->header.stamp;
      high.frame_count = 1;
      high_pub_.publish(high);
      high_view_.publish(high.cloud);
      et3::Cloud::Ptr far(new et3::Cloud);
      for (const auto &pt : *foreground)
        if ((pt.getVector3fMap() - origin_).norm() > far_distance_)
          far->push_back(pt);
      frames_.push_back({msg->header.stamp, far});
      // 滑动窗口保留 (当前时间-window,
      // 当前时间]；发布后不清空，空帧也推进窗口。
      // 仅累积已经去背景的远处点，不能把近处点或历史背景重复并入低频路。
      while (!frames_.empty() &&
             (msg->header.stamp - frames_.front().stamp).toSec() >=
                 window_ - 1e-8)
        frames_.pop_front();
      while (static_cast<int>(frames_.size()) > max_frames_) {
        frames_.pop_front();
        ROS_WARN_THROTTLE(
            2,
            "Accumulation frame cap reached; shorten window or increase cap");
      }
      if (next_low_.isZero() ||
          (msg->header.stamp - next_low_).toSec() >= -1e-8) {
        et3::Cloud::Ptr combined(new et3::Cloud);
        et3_radar_msgs::CloudWindow low;
        // 保留每个点真正来自哪一帧；重叠窗口重发旧点不能给轨迹增加确认次数。
        // 累积体素保留最新样本，而非把不同时刻的点平均成一个没有采集时间的点。
        if (low_leaf_ > 0) {
          using Key = std::tuple<int, int, int>;
          std::map<Key, std::pair<pcl::PointXYZ, ros::Time>> cells;
          for (const auto &f : frames_)
            for (const auto &p : *f.cloud)
              cells[{static_cast<int>(std::floor(p.x / low_leaf_)),
                     static_cast<int>(std::floor(p.y / low_leaf_)),
                     static_cast<int>(std::floor(p.z / low_leaf_))}] = {
                  p, f.stamp};
          for (const auto &c : cells) {
            combined->push_back(c.second.first);
            low.point_stamps.push_back(c.second.second);
          }
        } else {
          for (const auto &f : frames_)
            for (const auto &p : *f.cloud) {
              combined->push_back(p);
              low.point_stamps.push_back(f.stamp);
            }
        }
        low.cloud = et3::encode(*combined, msg->header);
        low.window_start =
            frames_.empty() ? msg->header.stamp : frames_.front().stamp;
        low.frame_count = frames_.size();
        low_pub_.publish(low);
        low_view_.publish(low.cloud);
        // 保留周期相位：10Hz 输入配置 3Hz 时应按 0.4/0.3/0.3s
        // 交替，不能每次重置变成 2.5Hz。
        if (next_low_.isZero())
          next_low_ = msg->header.stamp + ros::Duration(1.0 / hz_);
        else {
          const double periods =
              std::floor(
                  std::max(0.0, (msg->header.stamp - next_low_).toSec()) * hz_ +
                  1e-8) +
              1;
          next_low_ += ros::Duration(periods / hz_);
        }
      }
    } catch (const std::exception &e) {
      ROS_ERROR_THROTTLE(2, "Foreground: %s", e.what());
    }
  }

public:
  Foreground() {
    frame_ = et3::str(nh_, "map_frame", "map");
    min_range_ = et3::number(nh_, "min_range", 0.1, 0, true);
    background_distance_ = et3::number(p_, "background_distance", 0.18);
    far_distance_ = et3::number(p_, "far_distance_threshold", 8.0);
    et3::require(far_distance_ > min_range_,
                 "far threshold must exceed min_range");
    window_ = et3::number(p_, "accumulation_window_sec", 0.6);
    hz_ = et3::number(p_, "accumulated_hz", 2.0);
    et3::require(hz_ >= 1 && hz_ <= 5, "accumulated_hz must be in [1,5]");
    leaf_ = et3::number(p_, "voxel_size", 0.03, 0, true);
    low_leaf_ = et3::number(p_, "accumulated_voxel_size", 0.03, 0, true);
    max_frames_ = et3::integer(p_, "max_accumulated_frames", 100);
    high_pub_ =
        nh_.advertise<et3_radar_msgs::CloudWindow>("foreground/high", 3);
    low_pub_ = nh_.advertise<et3_radar_msgs::CloudWindow>("foreground/low", 3);
    high_view_ =
        nh_.advertise<sensor_msgs::PointCloud2>("foreground/high_cloud", 2);
    low_view_ =
        nh_.advertise<sensor_msgs::PointCloud2>("foreground/low_cloud", 2);
    tf_sub_ = nh_.subscribe("extrinsics", 1, &Foreground::transform, this);
    background_sub_ =
        nh_.subscribe("background", 1, &Foreground::background, this);
    cloud_sub_ = nh_.subscribe("cloud_map", 3, &Foreground::cloud, this);
  }
};
int main(int argc, char **argv) {
  ros::init(argc, argv, "foreground_Kdtree");
  try {
    Foreground node;
    ros::spin();
  } catch (const std::exception &e) {
    ROS_FATAL("%s", e.what());
    return 1;
  }
  return 0;
}
