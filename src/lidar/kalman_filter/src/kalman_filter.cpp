// 来源：按本项目双频去重和确认规则实现，卡尔曼做内部配对，发布原始观测。
#include <algorithm>
#include <array>
#include <deque>
#include <et3_radar/common.hpp>
#include <et3_radar/kalman.hpp>
#include <et3_radar_msgs/DetectionArray.h>
#include <et3_radar_msgs/TargetStateArray.h>
#include <visualization_msgs/MarkerArray.h>

class Tracker {
  using Observations = et3_radar_msgs::DetectionArray;
  using Detection = et3_radar_msgs::Detection;
  static constexpr auto kHighFrequency = Observations::HIGH;
  static constexpr auto kLowFrequency = Observations::LOW;
  struct Track {
    uint32_t id;
    et3::Kalman filter;
    ros::Time filter_stamp, latest_support_stamp;
    std::array<ros::Time, 2> last_hit_by_source;
    std::array<int, 2> consecutive_hits{{0, 0}};
    unsigned consecutive_missed_frames = 0;
    geometry_msgs::Vector3 size;
    geometry_msgs::Point last_measured_position;
    int source;
    bool confirmed = false;
  };
  struct PendingObservations {
    Observations observations;
    ros::WallTime arrival_wall_time;
  };
  ros::NodeHandle node_handle_, private_handle_{"~"};
  ros::Subscriber high_detection_subscriber_, low_detection_subscriber_;
  ros::Publisher track_publisher_, marker_publisher_;
  ros::WallTimer reorder_timer_;
  ros::Timer publish_timer_;
  std::vector<Track> tracks_;
  std::vector<PendingObservations> pending_observations_;
  std::deque<Observations> high_frequency_history_;
  std::string map_frame_;
  ros::Time last_received_stamps_[2], last_processed_stamp_;
  uint32_t next_track_id_ = 1;
  double nms_distance_threshold_, nms_time_window_, reorder_delay_,
      association_distance_, mahalanobis_gate_, acceleration_std_,
      measurement_std_[2];
  double lost_timeout_[2], confirmation_gap_[2], initial_position_std_,
      initial_velocity_std_, marker_lifetime_;
  int minimum_confirm_hits_, max_pending_frames_, max_tracks_;
  unsigned maximum_missed_frames_;
  bool use_internal_kf_ = true;
  static Eigen::Vector2d planarPosition(const Detection &detection) {
    return {detection.position.x, detection.position.y};
  }
  bool overlapsRecentHighObservation(const Eigen::Vector2d &position,
                                     ros::Time stamp) const {
    for (const auto &high_observations : high_frequency_history_) {
      const double age = (stamp - high_observations.header.stamp).toSec();
      if (age < -1e-8 || age > nms_time_window_ + 1e-8) {
        continue;
      }
      for (const auto &high_detection : high_observations.detections) {
        const Eigen::Vector2d offset =
            position - planarPosition(high_detection);
        if (offset.norm() < nms_distance_threshold_) {
          return true;
        }
      }
    }
    return false;
  }
  void receive(const Observations::ConstPtr &observations, int source) {
    if (observations->source != source ||
        !et3::acceptHeader(observations->header, map_frame_,
                           last_received_stamps_[source]))
      return;
    if (observations->window_start > observations->header.stamp) {
      ROS_WARN("Invalid observation window");
      return;
    }
    Observations valid = *observations;
    for (auto &detection : valid.detections) {
      if (detection.latest_stamp.isZero()) {
        detection.latest_stamp = observations->header.stamp;
      }
    }

    // 簇的最新支持点必须来自本次窗口，才能用于去重和计算轨迹寿命。
    const auto invalid_detection = [&](const Detection &detection) {
      const bool stamp_in_window =
          detection.latest_stamp >= observations->window_start &&
          detection.latest_stamp <= observations->header.stamp;
      const auto &position = detection.position;
      const bool finite_position = std::isfinite(position.x) &&
                                   std::isfinite(position.y) &&
                                   std::isfinite(position.z);
      const auto &size = detection.size;
      const bool finite_size = std::isfinite(size.x) && std::isfinite(size.y) &&
                               std::isfinite(size.z);
      const bool nonnegative_size = size.x >= 0 && size.y >= 0 && size.z >= 0;
      return !stamp_in_window || !finite_position || !finite_size ||
             !nonnegative_size;
    };
    const auto first_invalid = std::remove_if(
        valid.detections.begin(), valid.detections.end(), invalid_detection);
    valid.detections.erase(first_invalid, valid.detections.end());
    if (static_cast<int>(pending_observations_.size()) >= max_pending_frames_) {
      ROS_ERROR_THROTTLE(2, "Tracker queue full; dropping frame");
      return;
    }
    if (source == kHighFrequency)
      high_frequency_history_.push_back(valid);
    pending_observations_.push_back({valid, ros::WallTime::now()});
  }
  void high(const Observations::ConstPtr &observations) {
    receive(observations, kHighFrequency);
  }
  void low(const Observations::ConstPtr &observations) {
    receive(observations, kLowFrequency);
  }
  void expire(ros::Time reference_stamp) {
    const auto expired = [&](const Track &track) {
      // 任一路最近观测仍在有效期内就保留轨迹，低频轨迹可跨过高频的丢失超时。
      for (const auto source : {kHighFrequency, kLowFrequency}) {
        const auto last_hit_stamp = track.last_hit_by_source[source];
        if (last_hit_stamp.isZero()) {
          continue;
        }
        const double seconds_since_hit =
            (reference_stamp - last_hit_stamp).toSec();
        if (seconds_since_hit <= lost_timeout_[source]) {
          return false;
        }
      }
      return true;
    };
    const auto first_expired =
        std::remove_if(tracks_.begin(), tracks_.end(), expired);
    tracks_.erase(first_expired, tracks_.end());
  }

  void process(const Observations &observations) {
    const ros::Time stamp = observations.header.stamp;
    const int source = observations.source;
    if (!last_processed_stamp_.isZero() && stamp < last_processed_stamp_) {
      ROS_WARN_THROTTLE(2, "Late observations beyond reorder buffer discarded");
      return;
    }
    last_processed_stamp_ = stamp;
    expire(stamp);
    std::vector<Detection> detections;
    // 高频优先，低频框只在近期无邻近高频观测时参与关联。
    for (const auto &detection : observations.detections) {
      if (source == kLowFrequency &&
          overlapsRecentHighObservation(planarPosition(detection), stamp)) {
        continue;
      }
      detections.push_back(detection);
    }
    for (auto &track : tracks_) {
      // 以最近一次命中的来源计帧，避免两次低频检测之间的高频空帧耗尽额度。
      // 先计入本帧；下方配到更新的支持点才清零，重叠窗口里的旧点仍算漏检。
      if (source == track.source &&
          track.consecutive_missed_frames <= maximum_missed_frames_) {
        ++track.consecutive_missed_frames;
      }
      if (use_internal_kf_) {
        const double elapsed_seconds = (stamp - track.filter_stamp).toSec();
        track.filter.predict(elapsed_seconds, acceleration_std_);
      }
      track.filter_stamp = stamp;
    }

    struct AssociationCandidate {
      size_t track_index;
      size_t detection_index;
      // 开启内部 KF 时是马氏距离平方，关闭时是平面距离；都按从小到大贪心匹配。
      double cost;
    };
    std::vector<AssociationCandidate> association_candidates;
    const double measurement_std = measurement_std_[source];
    const double measurement_variance = measurement_std * measurement_std;
    for (size_t track_index = 0; track_index < tracks_.size(); ++track_index) {
      const auto &track = tracks_[track_index];
      // 关闭内部 KF 时，以最近一次有效实测位置为关联中心。
      const Eigen::Vector2d reference_position =
          use_internal_kf_
              ? track.filter.state.head<2>()
              : Eigen::Vector2d(track.last_measured_position.x,
                                track.last_measured_position.y);
      for (size_t detection_index = 0; detection_index < detections.size();
           ++detection_index) {
        const auto observed_position =
            planarPosition(detections[detection_index]);
        const double planar_distance =
            (reference_position - observed_position).norm();
        if (planar_distance > association_distance_) {
          continue;
        }
        if (!use_internal_kf_) {
          association_candidates.push_back(
              {track_index, detection_index, planar_distance});
          continue;
        }
        const double squared_mahalanobis_distance =
            track.filter.squaredMahalanobisDistance(observed_position,
                                                    measurement_variance);
        if (squared_mahalanobis_distance <= mahalanobis_gate_) {
          association_candidates.push_back(
              {track_index, detection_index, squared_mahalanobis_distance});
        }
      }
    }
    // 按马氏距离贪心匹配，每条轨迹和每个观测最多使用一次。
    std::sort(association_candidates.begin(), association_candidates.end(),
              [](const AssociationCandidate &left,
                 const AssociationCandidate &right) {
                return left.cost < right.cost;
              });
    std::vector<bool> matched_tracks(tracks_.size(), false);
    std::vector<bool> matched_detections(detections.size(), false);
    for (const auto &candidate : association_candidates) {
      if (matched_tracks[candidate.track_index] ||
          matched_detections[candidate.detection_index]) {
        continue;
      }
      auto &track = tracks_[candidate.track_index];
      const auto &detection = detections[candidate.detection_index];
      matched_tracks[candidate.track_index] = true;
      matched_detections[candidate.detection_index] = true;

      // 重叠窗口传来的旧支持点仍占用配对，防止另起轨迹，但不刷新滤波和确认次数。
      if (detection.latest_stamp <= track.latest_support_stamp) {
        continue;
      }
      if (use_internal_kf_) {
        track.filter.update(planarPosition(detection), measurement_variance);
      }
      track.consecutive_missed_frames = 0;
      track.last_measured_position = detection.position;
      track.size = detection.size;
      track.source = source;

      const auto previous_hit_stamp = track.last_hit_by_source[source];
      if (!previous_hit_stamp.isZero()) {
        const double gap_seconds =
            (detection.latest_stamp - previous_hit_stamp).toSec();
        if (gap_seconds > confirmation_gap_[source]) {
          track.consecutive_hits[source] = 0;
        }
      }
      ++track.consecutive_hits[source];
      track.latest_support_stamp = detection.latest_stamp;
      track.last_hit_by_source[source] = detection.latest_stamp;
      if (track.consecutive_hits[source] >= minimum_confirm_hits_) {
        track.confirmed = true;
      }
    }

    for (size_t track_index = 0; track_index < tracks_.size(); ++track_index) {
      if (matched_tracks[track_index]) {
        continue;
      }
      auto &track = tracks_[track_index];
      // 低频框被高频抑制并不等于低频漏检。这里只修改当前来源的计数。
      const Eigen::Vector2d track_position =
          use_internal_kf_
              ? Eigen::Vector2d(track.filter.state(0), track.filter.state(1))
              : Eigen::Vector2d(track.last_measured_position.x,
                                track.last_measured_position.y);
      if (source == kLowFrequency &&
          overlapsRecentHighObservation(track_position, stamp)) {
        continue;
      }
      track.consecutive_hits[source] = 0;
    }

    const double initial_position_variance =
        initial_position_std_ * initial_position_std_;
    const double initial_velocity_variance =
        initial_velocity_std_ * initial_velocity_std_;
    for (size_t detection_index = 0; detection_index < detections.size();
         ++detection_index) {
      if (static_cast<int>(tracks_.size()) >= max_tracks_) {
        break;
      }
      if (matched_detections[detection_index]) {
        continue;
      }
      const auto &detection = detections[detection_index];
      const double support_age_seconds =
          (stamp - detection.latest_stamp).toSec();
      if (support_age_seconds > lost_timeout_[source]) {
        continue;
      }
      Track track{};
      track.id = next_track_id_++;
      if (use_internal_kf_) {
        track.filter.state << detection.position.x, detection.position.y, 0, 0;
        track.filter.covariance.setZero();
        track.filter.covariance.diagonal() << initial_position_variance,
            initial_position_variance, initial_velocity_variance,
            initial_velocity_variance;
      }
      track.filter_stamp = stamp;
      track.latest_support_stamp = detection.latest_stamp;
      track.last_hit_by_source[source] = detection.latest_stamp;
      track.consecutive_hits[source] = 1;
      track.confirmed = minimum_confirm_hits_ <= 1;
      track.last_measured_position = detection.position;
      track.size = detection.size;
      track.source = source;
      tracks_.push_back(track);
    }
  }

  void drain(const ros::WallTimerEvent &) {
    // 用墙钟等待乱序消息，按点云采集时间处理。同一时间戳下优先处理高频。
    const auto earlier = [](const PendingObservations &left,
                            const PendingObservations &right) {
      const auto left_stamp = left.observations.header.stamp;
      const auto right_stamp = right.observations.header.stamp;
      if (left_stamp == right_stamp) {
        return left.observations.source < right.observations.source;
      }
      return left_stamp < right_stamp;
    };
    std::stable_sort(pending_observations_.begin(), pending_observations_.end(),
                     earlier);
    while (!pending_observations_.empty()) {
      const auto &next = pending_observations_.front();
      const double buffered_seconds =
          (ros::WallTime::now() - next.arrival_wall_time).toSec();
      if (buffered_seconds < reorder_delay_) {
        break;
      }
      const auto started = ros::SteadyTime::now();
      process(next.observations);
      const double elapsed_ms = (ros::SteadyTime::now() - started).toSec() * 1000;
      ROS_INFO_THROTTLE(1.0, "[TRACK] detections=%zu tracks=%zu buffer=%.1f ms update=%.3f ms",
                        next.observations.detections.size(), tracks_.size(),
                        buffered_seconds * 1000, elapsed_ms);
      pending_observations_.erase(pending_observations_.begin());
    }

    // 留出仲裁窗口、乱序等待时间和一秒余量，再按帧数限制兜底。
    const double history_retention_seconds =
        nms_time_window_ + reorder_delay_ + 1.0;
    while (!high_frequency_history_.empty() &&
           !last_processed_stamp_.isZero()) {
      const auto oldest_stamp = high_frequency_history_.front().header.stamp;
      const double history_age = (last_processed_stamp_ - oldest_stamp).toSec();
      if (history_age <= history_retention_seconds) {
        break;
      }
      high_frequency_history_.pop_front();
    }
    while (static_cast<int>(high_frequency_history_.size()) >
           max_pending_frames_) {
      high_frequency_history_.pop_front();
    }
  }

  void publish(const ros::TimerEvent &) {
    ros::Time now = ros::Time::now();
    if (now.isZero())
      return;
    expire(now);
    et3_radar_msgs::TargetStateArray output;
    output.header.stamp = now;
    output.header.frame_id = map_frame_;
    visualization_msgs::MarkerArray array;
    visualization_msgs::Marker clear;
    clear.header = output.header;
    clear.action = visualization_msgs::Marker::DELETEALL;
    array.markers.push_back(clear);
    for (const auto &track : tracks_) {
      const bool missed_too_many_frames =
          track.consecutive_missed_frames > maximum_missed_frames_;
      if (!track.confirmed || missed_too_many_frames || now < track.filter_stamp)
        continue;
      // 定时器可以重复发布同一观测。坐标与 last_seen 始终对应同一次有效命中。
      et3_radar_msgs::TargetState state;
      state.id = track.id;
      state.position = track.last_measured_position;
      state.size = track.size;
      state.predicted = false;
      state.last_seen = track.latest_support_stamp;
      state.last_source = track.source;
      output.targets.push_back(state);
      visualization_msgs::Marker box;
      box.header = output.header;
      box.ns = "tracks";
      box.id = track.id;
      box.type = visualization_msgs::Marker::CUBE;
      box.action = visualization_msgs::Marker::ADD;
      box.pose.position = state.position;
      box.pose.orientation.w = 1;
      box.scale.x = std::max(0.02, track.size.x);
      box.scale.y = std::max(0.02, track.size.y);
      box.scale.z = std::max(0.02, track.size.z);
      box.color.r = 0.1;
      box.color.g = 1.0;
      box.color.b = 0.2;
      box.color.a = 0.4;
      box.lifetime = ros::Duration(marker_lifetime_);
      array.markers.push_back(box);
      visualization_msgs::Marker text = box;
      text.ns = "ids";
      text.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
      text.pose.position.z += track.size.z / 2 + 0.2;
      text.scale.z = 0.18;
      text.color.a = 1;
      text.text = std::to_string(track.id);
      array.markers.push_back(text);
    }
    track_publisher_.publish(output);
    marker_publisher_.publish(array);
  }

public:
  Tracker() {
    map_frame_ = et3::readStringParameter(node_handle_, "map_frame", "map");
    nms_distance_threshold_ = et3::readNumberParameter(
        private_handle_, "nms_distance_threshold", 0.7);
    nms_time_window_ =
        et3::readNumberParameter(private_handle_, "nms_time_window", 0.1);
    reorder_delay_ = et3::readNumberParameter(private_handle_, "reorder_delay",
                                              0.12, 0, true);
    association_distance_ =
        et3::readNumberParameter(private_handle_, "association_distance", 1.2);
    mahalanobis_gate_ =
        et3::readNumberParameter(private_handle_, "mahalanobis_gate", 9.21);
    acceleration_std_ =
        et3::readNumberParameter(private_handle_, "acceleration_std", 2.0);
    measurement_std_[kHighFrequency] =
        et3::readNumberParameter(private_handle_, "high_measurement_std", 0.12);
    measurement_std_[kLowFrequency] =
        et3::readNumberParameter(private_handle_, "low_measurement_std", 0.35);
    lost_timeout_[kHighFrequency] =
        et3::readNumberParameter(private_handle_, "high_lost_timeout", 0.8);
    lost_timeout_[kLowFrequency] =
        et3::readNumberParameter(private_handle_, "low_lost_timeout", 3.0);
    confirmation_gap_[kHighFrequency] = et3::readNumberParameter(
        private_handle_, "high_confirmation_gap", 0.35);
    confirmation_gap_[kLowFrequency] =
        et3::readNumberParameter(private_handle_, "low_confirmation_gap", 1.5);
    initial_position_std_ =
        et3::readNumberParameter(private_handle_, "initial_position_std", 0.3);
    initial_velocity_std_ =
        et3::readNumberParameter(private_handle_, "initial_velocity_std", 2.0);
    marker_lifetime_ =
        et3::readNumberParameter(private_handle_, "marker_lifetime", 0.3);
    // false：关联只用最近一次实测 XY；true：沿用预测位置 + 马氏门限。
    // 省略该字段的旧配置按 true 处理，保持升级后行为不变。
    private_handle_.param<bool>("use_internal_kf", use_internal_kf_, true);
    minimum_confirm_hits_ =
        et3::readIntegerParameter(private_handle_, "min_confirm_hits", 3);
    maximum_missed_frames_ =
        et3::readIntegerParameter(private_handle_, "maximum_missed_frames", 4, 0);
    max_pending_frames_ =
        et3::readIntegerParameter(private_handle_, "max_pending_frames", 200);
    max_tracks_ = et3::readIntegerParameter(private_handle_, "max_tracks", 100);
    for (const auto source : {kHighFrequency, kLowFrequency})
      et3::require(lost_timeout_[source] > reorder_delay_ &&
                       confirmation_gap_[source] <= lost_timeout_[source],
                   "timeouts must exceed reorder delay and confirmation gap");
    const double publish_frequency_hz =
        et3::readNumberParameter(private_handle_, "publish_hz", 10);
    track_publisher_ =
        node_handle_.advertise<et3_radar_msgs::TargetStateArray>("tracks", 5);
    marker_publisher_ = node_handle_.advertise<visualization_msgs::MarkerArray>(
        "markers/tracks", 2);
    high_detection_subscriber_ =
        node_handle_.subscribe("detections/high", 50, &Tracker::high, this);
    low_detection_subscriber_ =
        node_handle_.subscribe("detections/low", 20, &Tracker::low, this);
    reorder_timer_ = node_handle_.createWallTimer(ros::WallDuration(0.01),
                                                  &Tracker::drain, this);
    publish_timer_ = node_handle_.createTimer(
        ros::Duration(1.0 / publish_frequency_hz), &Tracker::publish, this);
  }
};
int main(int argc, char **argv) {
  ros::init(argc, argv, "kalman_filter");
  try {
    Tracker node;
    ros::spin();
  } catch (const std::exception &error) {
    ROS_FATAL("%s", error.what());
    return 1;
  }
  return 0;
}
