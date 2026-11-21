#include <algorithm>
#include <array>
#include <deque>
#include <et3_radar/common.hpp>
#include <et3_radar/kalman.hpp>
#include <et3_radar_msgs/DetectionArray.h>
#include <et3_radar_msgs/TargetStateArray.h>
#include <numeric>
#include <visualization_msgs/MarkerArray.h>

class Tracker {
  using Observations = et3_radar_msgs::DetectionArray;
  using Detection = et3_radar_msgs::Detection;
  struct Track {
    uint32_t id;
    et3::Kalman kf;
    ros::Time state_stamp, last_seen, last_counted;
    std::array<ros::Time, 2> last_hit;
    std::array<int, 2> hits{{0, 0}};
    geometry_msgs::Vector3 size;
    double z;
    int source;
    bool confirmed = false;
  };
  struct Pending {
    Observations msg;
    ros::WallTime arrival;
  };
  ros::NodeHandle nh_, p_{"~"};
  ros::Subscriber high_, low_;
  ros::Publisher states_, markers_;
  ros::WallTimer process_timer_;
  ros::Timer publish_timer_;
  std::vector<Track> tracks_;
  std::vector<Pending> pending_;
  std::deque<Observations> high_history_;
  std::string frame_;
  ros::Time received_[2], processed_;
  uint32_t next_id_ = 1;
  double nms_distance_, nms_window_, reorder_delay_, association_distance_,
      gate_, accel_std_, noise_[2];
  double timeout_[2], confirm_gap_[2], initial_position_std_,
      initial_velocity_std_, prediction_horizon_, marker_lifetime_,
      predicted_after_;
  int confirm_hits_, max_pending_, max_tracks_;
  static Eigen::Vector2d xy(const Detection &d) {
    return {d.position.x, d.position.y};
  }
  bool overlapsHigh(const Eigen::Vector2d &pos, ros::Time stamp) const {
    for (const auto &high : high_history_) {
      const double age = (stamp - high.header.stamp).toSec();
      if (age < -1e-8 || age > nms_window_ + 1e-8)
        continue;
      for (const auto &det : high.detections)
        if ((pos - xy(det)).norm() < nms_distance_)
          return true;
    }
    return false;
  }
  void receive(const Observations::ConstPtr &msg, int source) {
    if (msg->source != source ||
        !et3::fresh(msg->header, frame_, received_[source]))
      return;
    if (msg->window_start > msg->header.stamp) {
      ROS_WARN("Invalid observation window");
      return;
    }
    Observations valid = *msg;
    for (auto &d : valid.detections)
      if (d.latest_stamp.isZero())
        d.latest_stamp = msg->header.stamp;
    valid.detections.erase(
        std::remove_if(valid.detections.begin(), valid.detections.end(),
                       [&](const Detection &d) {
                         return d.latest_stamp > msg->header.stamp ||
                                d.latest_stamp < msg->window_start ||
                                !std::isfinite(d.position.x) ||
                                !std::isfinite(d.position.y) ||
                                !std::isfinite(d.position.z) ||
                                !std::isfinite(d.size.x) ||
                                !std::isfinite(d.size.y) ||
                                !std::isfinite(d.size.z) || d.size.x < 0 ||
                                d.size.y < 0 || d.size.z < 0;
                       }),
        valid.detections.end());
    if (static_cast<int>(pending_.size()) >= max_pending_) {
      ROS_ERROR_THROTTLE(2, "Tracker queue full; dropping frame");
      return;
    }
    if (source == 0)
      high_history_.push_back(valid);
    pending_.push_back({valid, ros::WallTime::now()});
  }
  void high(const Observations::ConstPtr &m) { receive(m, 0); }
  void low(const Observations::ConstPtr &m) { receive(m, 1); }
  void expire(ros::Time time) {
    tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(),
                                 [&](const Track &t) {
                                   // 两路寿命分别计算并取并集：1Hz
                                   // 低频轨迹不会被 10Hz 空帧或短超时提前删掉。
                                   for (int s = 0; s < 2; ++s)
                                     if (!t.last_hit[s].isZero() &&
                                         (time - t.last_hit[s]).toSec() <=
                                             timeout_[s])
                                       return false;
                                   return true;
                                 }),
                  tracks_.end());
  }
  void process(const Observations &msg) {
    const ros::Time stamp = msg.header.stamp;
    const int source = msg.source;
    if (!processed_.isZero() && stamp < processed_) {
      ROS_WARN_THROTTLE(2, "Late observations beyond reorder buffer discarded");
      return;
    }
    processed_ = stamp;
    expire(stamp);
    std::vector<Detection> detections;
    // 按需求执行 XY 中心距离仲裁（并非 IoU
    // NMS）。全距离高频优先，历史窗口用采集时间。
    for (const auto &d : msg.detections)
      if (source == 0 || !overlapsHigh(xy(d), stamp))
        detections.push_back(d);
    for (auto &t : tracks_) {
      t.kf.predict((stamp - t.state_stamp).toSec(), accel_std_);
      t.state_stamp = stamp;
    }
    struct Pair {
      size_t track, det;
      double cost;
    };
    std::vector<Pair> pairs;
    const double variance = noise_[source] * noise_[source];
    for (size_t i = 0; i < tracks_.size(); ++i)
      for (size_t j = 0; j < detections.size(); ++j) {
        double distance =
            (tracks_[i].kf.x.head<2>() - xy(detections[j])).norm();
        double mahalanobis =
            tracks_[i].kf.distance2(xy(detections[j]), variance);
        if (distance <= association_distance_ && mahalanobis <= gate_)
          pairs.push_back({i, j, mahalanobis});
      }
    // 全局按代价排序的一对一贪心关联；双门限阻止协方差过大时吸附远处目标。
    // 密集交叉目标没有外观信息，仍可能换 ID；不能把几何跟踪 ID
    // 当作敌我/兵种身份。
    std::sort(pairs.begin(), pairs.end(),
              [](const Pair &a, const Pair &b) { return a.cost < b.cost; });
    std::vector<bool> used_track(tracks_.size(), false),
        used_det(detections.size(), false);
    for (const auto &pair : pairs) {
      if (used_track[pair.track] || used_det[pair.det])
        continue;
      auto &t = tracks_[pair.track];
      const auto &d = detections[pair.det];
      used_track[pair.track] = true;
      used_det[pair.det] = true;
      // 同一批历史点再次出现只占用关联，不更新状态/速度，也不延长寿命或增加确认次数。
      if (d.latest_stamp <= t.last_counted)
        continue;
      t.kf.update(xy(d), variance);
      t.z = d.position.z;
      t.size = d.size;
      t.last_seen = d.latest_stamp;
      t.source = source;
      if (!t.last_hit[source].isZero() &&
          (d.latest_stamp - t.last_hit[source]).toSec() > confirm_gap_[source])
        t.hits[source] = 0;
      // 每个来源独立连续计数；另一来源的漏检不会清零。相同时间只记一次，防止双频重复确认。
      if (t.last_counted != d.latest_stamp) {
        ++t.hits[source];
        t.last_counted = d.latest_stamp;
      }
      t.last_hit[source] = d.latest_stamp;
      t.confirmed = t.confirmed || t.hits[source] >= confirm_hits_;
      used_track[pair.track] = true;
      used_det[pair.det] = true;
    }
    for (size_t i = 0; i < tracks_.size(); ++i)
      if (!used_track[i]) {
        // 低频框被高频仲裁剔除不等于低频检测失败，不因此打断低频的确认序列。
        if (source == 1 && overlapsHigh(tracks_[i].kf.x.head<2>(), stamp))
          continue;
        tracks_[i].hits[source] = 0;
      }
    for (size_t j = 0; j < detections.size(); ++j)
      if (!used_det[j] && static_cast<int>(tracks_.size()) < max_tracks_) {
        const auto &d = detections[j];
        if ((stamp - d.latest_stamp).toSec() > timeout_[source])
          continue;
        Track t{};
        t.id = next_id_++;
        t.kf.x << d.position.x, d.position.y, 0, 0;
        t.kf.p.setZero();
        t.kf.p.diagonal() << initial_position_std_ * initial_position_std_,
            initial_position_std_ * initial_position_std_,
            initial_velocity_std_ * initial_velocity_std_,
            initial_velocity_std_ * initial_velocity_std_;
        t.state_stamp = stamp;
        t.last_seen = t.last_counted = d.latest_stamp;
        t.last_hit[source] = d.latest_stamp;
        t.hits[source] = 1;
        t.confirmed = confirm_hits_ <= 1;
        t.z = d.position.z;
        t.size = d.size;
        t.source = source;
        tracks_.push_back(t);
      }
  }
  void drain(const ros::WallTimerEvent &) {
    // 用墙钟仅等待传输乱序；滤波与 NMS 始终使用消息时间，兼容 /use_sim_time。
    std::stable_sort(pending_.begin(), pending_.end(),
                     [](const Pending &a, const Pending &b) {
                       return a.msg.header.stamp == b.msg.header.stamp
                                  ? a.msg.source < b.msg.source
                                  : a.msg.header.stamp < b.msg.header.stamp;
                     });
    while (!pending_.empty() &&
           (ros::WallTime::now() - pending_.front().arrival).toSec() >=
               reorder_delay_) {
      process(pending_.front().msg);
      pending_.erase(pending_.begin());
    }
    // 保留覆盖 NMS 及乱序缓冲的高频历史，避免低频先到时漏掉同时间的高频框。
    while (!high_history_.empty() && !processed_.isZero() &&
           (processed_ - high_history_.front().header.stamp).toSec() >
               nms_window_ + reorder_delay_ + 1.0)
      high_history_.pop_front();
    while (static_cast<int>(high_history_.size()) > max_pending_)
      high_history_.pop_front();
  }
  void publish(const ros::TimerEvent &) {
    ros::Time now = ros::Time::now();
    if (now.isZero())
      return;
    expire(now);
    et3_radar_msgs::TargetStateArray output;
    output.header.stamp = now;
    output.header.frame_id = frame_;
    visualization_msgs::MarkerArray array;
    visualization_msgs::Marker clear;
    clear.header = output.header;
    clear.action = visualization_msgs::Marker::DELETEALL;
    array.markers.push_back(clear);
    for (const auto &t : tracks_) {
      if (!t.confirmed || now < t.state_stamp)
        continue;
      // 发布时外推副本，不能提前推进滤波器，否则稍后到达的真实观测会变成“过去数据”。
      et3::Kalman predicted = t.kf;
      predicted.predict((now - t.state_stamp).toSec(), accel_std_);
      et3_radar_msgs::TargetState state;
      state.id = t.id;
      state.position.x = predicted.x[0];
      state.position.y = predicted.x[1];
      state.position.z = t.z;
      state.velocity.x = predicted.x[2];
      state.velocity.y = predicted.x[3];
      state.velocity.z = 0;
      state.size = t.size;
      for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
          state.covariance[i * 4 + j] = predicted.p(i, j);
      state.predicted = (now - t.last_seen).toSec() > predicted_after_;
      state.last_seen = t.last_seen;
      state.last_source = t.source;
      output.targets.push_back(state);
      visualization_msgs::Marker box;
      box.header = output.header;
      box.ns = "tracks";
      box.id = t.id;
      box.type = visualization_msgs::Marker::CUBE;
      box.action = visualization_msgs::Marker::ADD;
      box.pose.position = state.position;
      box.pose.orientation.w = 1;
      box.scale.x = std::max(0.02, t.size.x);
      box.scale.y = std::max(0.02, t.size.y);
      box.scale.z = std::max(0.02, t.size.z);
      box.color.r = state.predicted ? 1.0 : 0.1;
      box.color.g = 1.0;
      box.color.b = 0.2;
      box.color.a = 0.4;
      box.lifetime = ros::Duration(marker_lifetime_);
      array.markers.push_back(box);
      visualization_msgs::Marker arrow = box;
      arrow.ns = "velocity";
      arrow.type = visualization_msgs::Marker::ARROW;
      arrow.pose.position = geometry_msgs::Point();
      arrow.points.push_back(state.position);
      auto end = state.position;
      end.x += state.velocity.x * prediction_horizon_;
      end.y += state.velocity.y * prediction_horizon_;
      arrow.points.push_back(end);
      arrow.scale.x = 0.05;
      arrow.scale.y = 0.1;
      arrow.scale.z = 0.15;
      arrow.color.a = 1;
      array.markers.push_back(arrow);
      visualization_msgs::Marker text = box;
      text.ns = "ids";
      text.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
      text.pose.position.z += t.size.z / 2 + 0.2;
      text.scale.z = 0.18;
      text.color.a = 1;
      text.text = std::to_string(t.id) + (state.predicted ? " predicted" : "");
      array.markers.push_back(text);
    }
    states_.publish(output);
    markers_.publish(array);
  }

public:
  Tracker() {
    frame_ = et3::str(nh_, "map_frame", "map");
    nms_distance_ = et3::number(p_, "nms_distance_threshold", 0.7);
    nms_window_ = et3::number(p_, "nms_time_window", 0.1);
    reorder_delay_ = et3::number(p_, "reorder_delay", 0.12, 0, true);
    association_distance_ = et3::number(p_, "association_distance", 1.2);
    gate_ = et3::number(p_, "mahalanobis_gate", 9.21);
    accel_std_ = et3::number(p_, "acceleration_std", 2.0);
    noise_[0] = et3::number(p_, "high_measurement_std", 0.12);
    noise_[1] = et3::number(p_, "low_measurement_std", 0.35);
    timeout_[0] = et3::number(p_, "high_lost_timeout", 0.8);
    timeout_[1] = et3::number(p_, "low_lost_timeout", 3.0);
    confirm_gap_[0] = et3::number(p_, "high_confirmation_gap", 0.35);
    confirm_gap_[1] = et3::number(p_, "low_confirmation_gap", 1.5);
    initial_position_std_ = et3::number(p_, "initial_position_std", 0.3);
    initial_velocity_std_ = et3::number(p_, "initial_velocity_std", 2.0);
    prediction_horizon_ = et3::number(p_, "prediction_horizon", 0.5);
    marker_lifetime_ = et3::number(p_, "marker_lifetime", 0.3);
    predicted_after_ = et3::number(p_, "predicted_after", 0.25);
    confirm_hits_ = et3::integer(p_, "min_confirm_hits", 3);
    max_pending_ = et3::integer(p_, "max_pending_frames", 200);
    max_tracks_ = et3::integer(p_, "max_tracks", 100);
    for (int s = 0; s < 2; ++s)
      et3::require(timeout_[s] > reorder_delay_ &&
                       confirm_gap_[s] <= timeout_[s],
                   "timeouts must exceed reorder delay and confirmation gap");
    double hz = et3::number(p_, "publish_hz", 10);
    states_ = nh_.advertise<et3_radar_msgs::TargetStateArray>("tracks", 5);
    markers_ =
        nh_.advertise<visualization_msgs::MarkerArray>("markers/tracks", 2);
    high_ = nh_.subscribe("detections/high", 50, &Tracker::high, this);
    low_ = nh_.subscribe("detections/low", 20, &Tracker::low, this);
    process_timer_ =
        nh_.createWallTimer(ros::WallDuration(0.01), &Tracker::drain, this);
    publish_timer_ =
        nh_.createTimer(ros::Duration(1 / hz), &Tracker::publish, this);
  }
};
int main(int argc, char **argv) {
  ros::init(argc, argv, "kalman_filter");
  try {
    Tracker node;
    ros::spin();
  } catch (const std::exception &e) {
    ROS_FATAL("%s", e.what());
    return 1;
  }
  return 0;
}
