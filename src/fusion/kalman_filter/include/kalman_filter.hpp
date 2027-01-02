// 来源：T-DT_Radar/src/fusion/kalman_filter/include/kalman_filter.h。
// 原节点订阅点云、相机 DetectResult 和无线电 Position，用 12 个槽维护雷达/无线电双源状态。
// 本工程改为订阅本仓库的激光雷达轨迹、相机观测、无线电位置和己方颜色，并增加
// “无线电 -> 相机+激光雷达 -> 仅相机”的回退链与按来源统计的连续漏检帧数。
#pragma once

#include <deque>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <optional>
#include <vector>

#include <Eigen/Dense>
#include <ros/ros.h>
#include <visualization_msgs/MarkerArray.h>

#include <et3_radar_msgs/TargetStateArray.h>
#include <et3_radio_interface/Position.h>
#include <et3_vision_interface/CameraObservationArray.h>
#include <et3_vision_interface/FusionTargetArray.h>
#include <et3_vision_interface/MatchInfo.h>

#include "filter_plus.hpp"

namespace et3_fusion {

// 单个来源的最近有效观测。漏检期间只保留坐标和原始观测时间，不做跨帧预测。
struct SourceObservation {
    bool valid = false;
    Eigen::Vector2d position = Eigen::Vector2d::Zero();
    double observation_time_seconds = 0.0;
    int consecutive_missed_frames = 0;
};

// 一个目标槽（0~5 蓝方，6~11 红方）的融合状态。
struct TargetFusionState {
    SourceObservation radio;
    SourceObservation camera;
    SourceObservation lidar;
    std::unique_ptr<TargetFilter> radio_filter;
    std::unique_ptr<TargetFilter> vision_filter;  // 相机 + 激光雷达共用
    std::deque<SourceObservation> camera_history;
    std::optional<uint32_t> lidar_id;
    int target_id = -1;
    uint8_t last_source = 0;
    double last_output_time_seconds = 0.0;
};

struct FusionParameters {
    std::string map_frame = "map";
    std::string input_mode = "camera_lidar";  // camera_lidar 或 camera_radio
    double publish_period_seconds = 0.05;
    double prediction_horizon_seconds = 0.4;
    bool radio_uses_latest_measurement_directly = true;

    double radio_observation_timeout_seconds = 1.0;
    double camera_observation_timeout_seconds = 1.0;
    double lidar_observation_timeout_seconds = 1.5;

    int radio_maximum_missed_frames = 5;
    int camera_maximum_missed_frames = 5;
    int lidar_maximum_missed_frames = 5;

    double lidar_camera_time_window_seconds = 1.0;
    double lidar_camera_gate_meters = 0.9;
    double association_hold_seconds = 1.5;
    double association_switch_penalty_meters = 0.10;
    int association_history_length = 20;

    double process_noise_position = 10.0;
    double process_noise_velocity = 100.0;
    double initial_position_variance = 1.0;
    double initial_velocity_variance = 9.0;
    double camera_measurement_variance = 1.0;
    double lidar_measurement_variance = 0.25;
    double radio_measurement_variance = 0.25;
    double maximum_prediction_interval_seconds = 0.5;

    int default_self_color = -1;
    bool mirror_when_self_blue = true;
    double field_length_m = 28.0;
    double field_width_m = 15.0;
    double field_to_map_yaw_deg = 0.0;
    double field_to_map_x_m = 0.0;
    double field_to_map_y_m = 0.0;
    int ignored_sentinel_x_cm = 2800;
    int ignored_sentinel_y_cm = 1500;

    std::vector<int> robot_numbers = {1, 2, 3, 4, 6, 7};
};

class FusionNode {
public:
    FusionNode(ros::NodeHandle& node_handle, ros::NodeHandle& private_handle);

private:
    ros::SteadyTime last_report_;
    void load_parameters(const ros::NodeHandle& private_handle);
    void lidar_callback(const et3_radar_msgs::TargetStateArray::ConstPtr& message);
    void camera_callback(const et3_vision_interface::CameraObservationArray::ConstPtr& message);
    void radio_callback(const et3_radio_interface::Position::ConstPtr& message);
    void match_info_callback(const et3_vision_interface::MatchInfo::ConstPtr& message);
    void publish_timer_callback(const ros::TimerEvent&);

    TargetFilter::Parameters filter_parameters(double measurement_variance) const;
    int target_id_for(int side, int robot_id) const;
    int side_for(int target_id) const;
    int robot_number_for(int target_id) const;
    Eigen::Vector2d field_to_map(double x_m, double y_m) const;
    double message_age_seconds(double observation_time_seconds, double now_seconds) const;
    void count_miss(SourceObservation& observation, int maximum_missed_frames) const;
    void update_source(SourceObservation& observation, const Eigen::Vector2d& position,
                       double observation_time_seconds) const;
    bool update_vision(TargetFusionState& target, const Eigen::Vector2d& position,
                       double stamp, double variance);
    void publish_markers(const et3_vision_interface::FusionTargetArray& result,
                         const ros::Time& stamp);

    FusionParameters parameters_;
    std::vector<TargetFusionState> targets_;
    std::map<uint32_t, double> last_seen_by_track_;
    double last_camera_frame_ = 0.0;
    double last_lidar_frame_ = 0.0;
    double last_radio_frame_ = 0.0;
    int self_color_ = -1;
    double field_to_map_yaw_radians_ = 0.0;

    ros::Subscriber lidar_subscriber_;
    ros::Subscriber camera_subscriber_;
    ros::Subscriber radio_subscriber_;
    ros::Subscriber match_info_subscriber_;
    ros::Publisher fusion_publisher_;
    ros::Publisher marker_publisher_;
    ros::Timer publish_timer_;
};

}  // namespace et3_fusion
