// 来源：T-DT_Radar/src/fusion/kalman_filter/src/kalman_filter.cpp。
// 保留 T-DT 的 12 槽结构、无线电优先、SourceState 回退和 0.4 s 前向预测；数据来源改为
// 本仓库的激光雷达轨迹 / 相机观测 / 官方无线电位置。回退链：
//   无线电有效 -> 直接使用最新无线电位置；
//   否则相机或激光雷达有效 -> 使用相机+激光雷达滤波位置（只有相机时为相机位置）；
//   全部无效 -> 不输出。
#include "kalman_filter.hpp"
#include "assignment.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <iomanip>
#include <sstream>
#include <limits>
#include <map>

#include <geometry_msgs/Point.h>
#include <std_msgs/ColorRGBA.h>
#include <visualization_msgs/Marker.h>

namespace et3_fusion {
namespace {

constexpr double kTimeEpsilon = 1e-6;

std_msgs::ColorRGBA source_color(uint8_t source) {
    std_msgs::ColorRGBA color;
    color.a = 1.0f;
    switch (source) {
        case et3_vision_interface::FusionTarget::SOURCE_RADIO:
            color.r = 1.0f; color.g = 0.8f; color.b = 0.2f;
            break;
        case et3_vision_interface::FusionTarget::SOURCE_CAMERA_LIDAR:
            color.r = 0.2f; color.g = 1.0f; color.b = 0.3f;
            break;
        case et3_vision_interface::FusionTarget::SOURCE_CAMERA:
            color.r = 0.2f; color.g = 0.6f; color.b = 1.0f;
            break;
        default:
            color.r = 0.8f; color.g = 0.8f; color.b = 0.8f;
            break;
    }
    return color;
}

}  // namespace

FusionNode::FusionNode(ros::NodeHandle& node_handle, ros::NodeHandle& private_handle)
    : targets_(12) {
    load_parameters(private_handle);
    for (int index = 0; index < 12; ++index) targets_[index].target_id = index;
    self_color_ = parameters_.default_self_color;
    field_to_map_yaw_radians_ = parameters_.field_to_map_yaw_deg * M_PI / 180.0;

    camera_subscriber_ =
        node_handle.subscribe("camera/observations", 5, &FusionNode::camera_callback, this);
    // camera_radio 模式不使用激光雷达；相机+雷达模式保留雷达订阅。
    if (parameters_.input_mode != "camera_radio") {
        lidar_subscriber_ =
            node_handle.subscribe("tracks", 5, &FusionNode::lidar_callback, this);
    }
    radio_subscriber_ =
        node_handle.subscribe("radio/position", 5, &FusionNode::radio_callback, this);
    match_info_subscriber_ =
        node_handle.subscribe("radio/match_info", 5, &FusionNode::match_info_callback, this);
    fusion_publisher_ = node_handle.advertise<et3_vision_interface::FusionTargetArray>(
        "fusion/targets", 5);
    marker_publisher_ =
        node_handle.advertise<visualization_msgs::MarkerArray>("fusion/markers", 1);
    publish_timer_ = node_handle.createTimer(
        ros::Duration(parameters_.publish_period_seconds),
        &FusionNode::publish_timer_callback, this);
}

void FusionNode::load_parameters(const ros::NodeHandle& private_handle) {
    auto read_double = [&](const std::string& name, double& value) {
        private_handle.param<double>(name, value, value);
    };
    auto read_int = [&](const std::string& name, int& value) {
        private_handle.param<int>(name, value, value);
    };
    auto read_bool = [&](const std::string& name, bool& value) {
        private_handle.param<bool>(name, value, value);
    };

    private_handle.param<std::string>("map_frame", parameters_.map_frame, parameters_.map_frame);
    private_handle.param<std::string>("input_mode", parameters_.input_mode, parameters_.input_mode);
    if (parameters_.input_mode != "camera_lidar"
        && parameters_.input_mode != "camera_radio")
        throw std::runtime_error("input_mode 必须是 camera_lidar 或 camera_radio");
    read_double("publish_period_seconds", parameters_.publish_period_seconds);
    read_double("prediction_horizon_seconds", parameters_.prediction_horizon_seconds);
    read_bool("radio_uses_latest_measurement_directly",
              parameters_.radio_uses_latest_measurement_directly);

    read_double("radio_observation_timeout_seconds",
                parameters_.radio_observation_timeout_seconds);
    read_double("camera_observation_timeout_seconds",
                parameters_.camera_observation_timeout_seconds);
    read_double("lidar_observation_timeout_seconds",
                parameters_.lidar_observation_timeout_seconds);

    read_int("radio_maximum_missed_frames", parameters_.radio_maximum_missed_frames);
    read_int("camera_maximum_missed_frames", parameters_.camera_maximum_missed_frames);
    read_int("lidar_maximum_missed_frames", parameters_.lidar_maximum_missed_frames);

    read_double("lidar_camera_time_window_seconds",
                parameters_.lidar_camera_time_window_seconds);
    read_double("lidar_camera_gate_meters", parameters_.lidar_camera_gate_meters);
    read_double("association_hold_seconds", parameters_.association_hold_seconds);
    read_double("association_switch_penalty_meters", parameters_.association_switch_penalty_meters);
    read_int("association_history_length", parameters_.association_history_length);

    read_double("process_noise_position", parameters_.process_noise_position);
    read_double("process_noise_velocity", parameters_.process_noise_velocity);
    read_double("initial_position_variance", parameters_.initial_position_variance);
    read_double("initial_velocity_variance", parameters_.initial_velocity_variance);
    read_double("camera_measurement_variance", parameters_.camera_measurement_variance);
    read_double("lidar_measurement_variance", parameters_.lidar_measurement_variance);
    read_double("radio_measurement_variance", parameters_.radio_measurement_variance);
    read_double("maximum_prediction_interval_seconds",
                parameters_.maximum_prediction_interval_seconds);

    read_int("default_self_color", parameters_.default_self_color);
    read_bool("mirror_when_self_blue", parameters_.mirror_when_self_blue);
    read_double("field_length_m", parameters_.field_length_m);
    read_double("field_width_m", parameters_.field_width_m);
    read_double("field_to_map_yaw_deg", parameters_.field_to_map_yaw_deg);
    read_double("field_to_map_x_m", parameters_.field_to_map_x_m);
    read_double("field_to_map_y_m", parameters_.field_to_map_y_m);
    read_int("ignored_sentinel_x_cm", parameters_.ignored_sentinel_x_cm);
    read_int("ignored_sentinel_y_cm", parameters_.ignored_sentinel_y_cm);

    XmlRpc::XmlRpcValue robot_numbers;
    if (private_handle.getParam("robot_numbers", robot_numbers)
        && robot_numbers.getType() == XmlRpc::XmlRpcValue::TypeArray
        && robot_numbers.size() == 6) {
        parameters_.robot_numbers.clear();
        for (int index = 0; index < 6; ++index)
            parameters_.robot_numbers.push_back(static_cast<int>(robot_numbers[index]));
    }
    if (parameters_.robot_numbers.size() != 6)
        throw std::runtime_error("robot_numbers 必须包含 6 个机器人编号");
    if (!(parameters_.publish_period_seconds > 0.0)
        || !(parameters_.lidar_camera_time_window_seconds >= 0.0))
        throw std::runtime_error("融合时间参数必须为正数");

    if (parameters_.association_history_length < 1 || !(parameters_.lidar_camera_gate_meters > 0)
        || !(parameters_.association_hold_seconds >= 0)
        || !(parameters_.association_switch_penalty_meters >= 0)
        || !(parameters_.maximum_prediction_interval_seconds > 0)
        || !(parameters_.camera_measurement_variance > 0) || !(parameters_.lidar_measurement_variance > 0)
        || !(parameters_.radio_measurement_variance > 0) || !(parameters_.initial_position_variance > 0)
        || !(parameters_.initial_velocity_variance > 0) || !(parameters_.process_noise_position >= 0)
        || !(parameters_.process_noise_velocity >= 0))
        throw std::runtime_error("融合历史长度、关联门限或滤波方差无效");

    ROS_INFO_STREAM("fusion: mode " << parameters_.input_mode
                                     << ", radio timeout "
                                     << parameters_.radio_observation_timeout_seconds
                                             << " s, camera timeout "
                                             << parameters_.camera_observation_timeout_seconds
                                             << " s, lidar timeout "
                                             << parameters_.lidar_observation_timeout_seconds
                                             << " s");
}

TargetFilter::Parameters FusionNode::filter_parameters(double measurement_variance) const {
    TargetFilter::Parameters result;
    result.process_noise_position = parameters_.process_noise_position;
    result.process_noise_velocity = parameters_.process_noise_velocity;
    result.initial_position_variance = parameters_.initial_position_variance;
    result.initial_velocity_variance = parameters_.initial_velocity_variance;
    result.measurement_variance = measurement_variance;
    result.maximum_prediction_interval_seconds =
        parameters_.maximum_prediction_interval_seconds;
    result.history_length = parameters_.association_history_length;
    return result;
}

int FusionNode::target_id_for(int side, int robot_id) const {
    const auto iterator =
        std::find(parameters_.robot_numbers.begin(), parameters_.robot_numbers.end(), robot_id);
    if (iterator == parameters_.robot_numbers.end()) return -1;
    const int index = static_cast<int>(std::distance(parameters_.robot_numbers.begin(), iterator));
    if (side == 0) return index;
    if (side == 2) return 6 + index;
    return -1;
}

int FusionNode::side_for(int target_id) const { return target_id < 6 ? 0 : 2; }

int FusionNode::robot_number_for(int target_id) const {
    const int index = std::max(0, std::min(5, target_id < 6 ? target_id : target_id - 6));
    return parameters_.robot_numbers[index];
}

Eigen::Vector2d FusionNode::field_to_map(double x_m, double y_m) const {
    // 官方无线电坐标先按己方颜色镜像（蓝方时翻转 180°），再旋转平移到 lidar 的 map。
    double field_x = x_m;
    double field_y = y_m;
    if (self_color_ == 0 && parameters_.mirror_when_self_blue) {
        field_x = parameters_.field_length_m - x_m;
        field_y = parameters_.field_width_m - y_m;
    }
    const double cosine = std::cos(field_to_map_yaw_radians_);
    const double sine = std::sin(field_to_map_yaw_radians_);
    return Eigen::Vector2d(cosine * field_x - sine * field_y + parameters_.field_to_map_x_m,
                           sine * field_x + cosine * field_y + parameters_.field_to_map_y_m);
}

double FusionNode::message_age_seconds(double observation_time_seconds,
                                       double now_seconds) const {
    return std::max(0.0, now_seconds - observation_time_seconds);
}

void FusionNode::count_miss(SourceObservation& observation, int maximum_missed_frames) const {
    if (!observation.valid) return;
    ++observation.consecutive_missed_frames;
    // 最近命中的检测来源连续漏检超过配置帧数后停止输出；坐标和时间保留给调试。
    if (observation.consecutive_missed_frames > maximum_missed_frames) observation.valid = false;
}

void FusionNode::update_source(SourceObservation& observation, const Eigen::Vector2d& position,
                               double observation_time_seconds) const {
    observation.valid = true;
    observation.position = position;
    observation.observation_time_seconds = observation_time_seconds;
    observation.consecutive_missed_frames = 0;
}

bool FusionNode::update_vision(TargetFusionState& target, const Eigen::Vector2d& position,
                               double stamp, double variance) {
    if (target.vision_filter)
        return target.vision_filter->update(position, stamp, variance);
    target.vision_filter = std::make_unique<TargetFilter>(position, stamp, filter_parameters(variance));
    return true;
}

void FusionNode::camera_callback(
    const et3_vision_interface::CameraObservationArray::ConstPtr& message) {
    const double stamp = message->header.stamp.toSec();
    if (stamp <= last_camera_frame_ || (!message->header.frame_id.empty()
        && message->header.frame_id != parameters_.map_frame)) return;
    last_camera_frame_ = stamp;

    // 同一帧同一身份只保留一次观测，优先选择装甲识别和检测置信度高的组合。
    std::array<const et3_vision_interface::CameraObservation*, 12> best{};
    auto score = [](const auto& obs) {
        return std::make_pair(obs.class_confidence, obs.confidence);
    };
    for (const auto& obs : message->observations) {
        const int slot = target_id_for(obs.side, obs.robot_id);
        if (slot < 0 || !obs.position_valid || !std::isfinite(obs.x_m) || !std::isfinite(obs.y_m)
            || !std::isfinite(obs.confidence) || !std::isfinite(obs.class_confidence)) continue;
        if (!best[slot] || score(obs) > score(*best[slot])) best[slot] = &obs;
    }
    for (int slot = 0; slot < 12; ++slot) {
        auto& target = targets_[slot];
        if (!best[slot]) {
            count_miss(target.camera, parameters_.camera_maximum_missed_frames);
            continue;
        }
        const Eigen::Vector2d position(best[slot]->x_m, best[slot]->y_m);
        if (!update_vision(target, position, stamp, parameters_.camera_measurement_variance)) continue;
        update_source(target.camera, position, stamp);
        target.camera_history.push_back(target.camera);
        if (static_cast<int>(target.camera_history.size()) > parameters_.association_history_length)
            target.camera_history.pop_front();
    }
}

void FusionNode::lidar_callback(const et3_radar_msgs::TargetStateArray::ConstPtr& message) {
    const double frame_time = message->header.stamp.toSec();
    if (frame_time <= last_lidar_frame_ || (!message->header.frame_id.empty()
        && message->header.frame_id != parameters_.map_frame)) return;
    last_lidar_frame_ = frame_time;
    struct Measurement {
        uint32_t id;
        double stamp;
        Eigen::Vector2d position;
    };
    std::map<uint32_t, Measurement> unique;
    for (const auto& track : message->targets) {
        const double stamp = track.last_seen.isZero() ? frame_time : track.last_seen.toSec();
        const Eigen::Vector2d position(track.position.x, track.position.y);
        if (track.predicted || !position.allFinite() || stamp > frame_time + kTimeEpsilon
            || frame_time - stamp > parameters_.lidar_observation_timeout_seconds) continue;
        const auto old = last_seen_by_track_.find(track.id);
        if (old != last_seen_by_track_.end() && stamp <= old->second + kTimeEpsilon) continue;
        const auto entry = unique.find(track.id);
        if (entry == unique.end() || stamp > entry->second.stamp)
            unique[track.id] = {track.id, stamp, position};
    }
    std::vector<Measurement> tracks;
    for (const auto& entry : unique) {
        tracks.push_back(entry.second);
        last_seen_by_track_[entry.first] = entry.second.stamp;
    }
    for (auto it = last_seen_by_track_.begin(); it != last_seen_by_track_.end();) {
        if (frame_time - it->second > parameters_.lidar_observation_timeout_seconds)
            it = last_seen_by_track_.erase(it);
        else ++it;
    }

    // 以雷达实测时刻查找相机历史。先匹配门内观测，再允许短时遮挡的原轨迹延续。
    // 各行均有空位，门外轨迹永远比空位代价高。按轨迹 ID 排序使平局可复现。
    const int n = tracks.size();
    constexpr double unmatched = 1000.0;
    std::vector<std::vector<double>> costs(12, std::vector<double>(n + 12, unmatched));
    for (int slot = 0; slot < 12; ++slot) {
        auto& target = targets_[slot];
        if (frame_time - target.lidar.observation_time_seconds > parameters_.association_hold_seconds)
            target.lidar_id.reset();
        for (int j = 0; j < n; ++j) {
            const auto& track = tracks[j];
            double& cost = costs[slot][j];
            cost = 2 * unmatched;
            if (track.stamp <= target.lidar.observation_time_seconds + kTimeEpsilon) continue;
            const bool same_id = target.lidar_id == track.id;
            const SourceObservation* nearest = nullptr;
            double dt = parameters_.lidar_camera_time_window_seconds;
            if (target.camera.valid && frame_time - target.camera.observation_time_seconds
                                       <= parameters_.camera_observation_timeout_seconds) {
                for (const auto& sample : target.camera_history) {
                    const double diff = std::abs(sample.observation_time_seconds - track.stamp);
                    if (diff <= dt) {
                        dt = diff;
                        nearest = &sample;
                    }
                }
            }
            if (!nearest) {
                if (same_id && frame_time - target.camera.observation_time_seconds
                               <= parameters_.association_hold_seconds) cost = unmatched - 1.0;
                continue;
            }
            const double distance = (track.position - nearest->position).norm();
            if (distance > parameters_.lidar_camera_gate_meters) continue;
            const double penalty = target.lidar_id && !same_id
                                   ? parameters_.association_switch_penalty_meters : 0.0;
            cost = (distance + penalty) / (parameters_.lidar_camera_gate_meters
                                            + parameters_.association_switch_penalty_meters);
        }
    }
    const auto assigned = minimum_cost_assignment(costs);
    for (int slot = 0; slot < 12; ++slot) {
        auto& target = targets_[slot];
        const int j = assigned[slot];
        if (j >= n || costs[slot][j] >= unmatched) {
            count_miss(target.lidar, parameters_.lidar_maximum_missed_frames);
            continue;
        }
        const auto& track = tracks[j];
        if (!update_vision(target, track.position, track.stamp, parameters_.lidar_measurement_variance))
            continue;
        for (auto& other : targets_) {
            if (&other != &target && other.lidar_id == track.id) {
                other.lidar_id.reset();
                other.lidar.valid = false;
            }
        }
        target.lidar_id = track.id;
        update_source(target.lidar, track.position, track.stamp);
    }
}

void FusionNode::radio_callback(const et3_radio_interface::Position::ConstPtr& message) {
    const double stamp = message->header.stamp.toSec();
    if (stamp <= last_radio_frame_) return;
    last_radio_frame_ = stamp;
    if (self_color_ != 0 && self_color_ != 2) {
        ROS_WARN_THROTTLE(5.0, "尚未收到己方颜色，无线电位置暂不参与融合");
        return;
    }
    for (auto& target : targets_)
        count_miss(target.radio, parameters_.radio_maximum_missed_frames);

    for (int index = 0; index < 6; ++index) {
        const int x_cm = static_cast<int>(message->x_cm[index]);
        const int y_cm = static_cast<int>(message->y_cm[index]);
        const bool empty = (x_cm == 0 && y_cm == 0)
                           || (x_cm == parameters_.ignored_sentinel_x_cm
                               && y_cm == parameters_.ignored_sentinel_y_cm);
        if (empty) continue;
        // T-DT 约定：蓝方时敌方是红方，占用 6~11 号槽；红方时敌方是蓝方，占用 0~5 号槽。
        const int target_id = self_color_ == 0 ? index + 6 : index;
        const Eigen::Vector2d position = field_to_map(x_cm / 100.0, y_cm / 100.0);
        if (!position.allFinite()) continue;
        TargetFusionState& target = targets_[target_id];
        update_source(target.radio, position, stamp);
        if (!target.radio_filter) {
            target.radio_filter = std::make_unique<TargetFilter>(
                position, stamp, filter_parameters(parameters_.radio_measurement_variance));
        } else {
            target.radio_filter->update(position, stamp, parameters_.radio_measurement_variance);
        }
    }
}

void FusionNode::match_info_callback(const et3_vision_interface::MatchInfo::ConstPtr& message) {
    if (message->self_color == 0 || message->self_color == 2) {
        self_color_ = message->self_color;
    }
}

void FusionNode::publish_markers(const et3_vision_interface::FusionTargetArray& result,
                                 const ros::Time& stamp) {
    visualization_msgs::MarkerArray markers;
    for (const auto& target : result.targets) {
        visualization_msgs::Marker marker;
        marker.header.frame_id = parameters_.map_frame;
        marker.header.stamp = stamp;
        marker.ns = "fusion";
        marker.id = target.target_id;
        marker.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
        marker.action = target.valid ? visualization_msgs::Marker::ADD
                                     : visualization_msgs::Marker::DELETE;
        if (target.valid) {
            marker.pose.position.x = target.x_m;
            marker.pose.position.y = target.y_m;
            marker.pose.position.z = 0.5;
            marker.pose.orientation.w = 1.0;
            marker.scale.z = 0.5;
            marker.color = source_color(target.source);
            marker.text = "ID " + std::to_string(target.target_id) + " src "
                          + std::to_string(target.source);
        }
        markers.markers.push_back(marker);
    }
    marker_publisher_.publish(markers);
}

void FusionNode::publish_timer_callback(const ros::TimerEvent&) {
    const ros::Time now = ros::Time::now();
    const auto started = ros::SteadyTime::now();
    const double now_seconds = now.toSec();
    et3_vision_interface::FusionTargetArray result;
    result.header.stamp = now;
    result.header.frame_id = parameters_.map_frame;
    result.targets.reserve(12);

    for (int target_id = 0; target_id < 12; ++target_id) {
        TargetFusionState& target = targets_[target_id];
        // 分别表达三个来源已经过去的观测时间和是否仍在有效期内，便于逐项排查回退原因。
        const double radio_observation_age_seconds =
            message_age_seconds(target.radio.observation_time_seconds, now_seconds);
        const double camera_observation_age_seconds =
            message_age_seconds(target.camera.observation_time_seconds, now_seconds);
        const double lidar_observation_age_seconds =
            message_age_seconds(target.lidar.observation_time_seconds, now_seconds);
        const bool radio_valid =
            target.radio.valid
            && radio_observation_age_seconds <= parameters_.radio_observation_timeout_seconds;
        const bool camera_valid =
            target.camera.valid
            && camera_observation_age_seconds <= parameters_.camera_observation_timeout_seconds;
        const bool lidar_valid =
            parameters_.input_mode != "camera_radio" && target.lidar.valid
            && lidar_observation_age_seconds <= parameters_.lidar_observation_timeout_seconds;

        et3_vision_interface::FusionTarget output;
        output.target_id = target_id;
        output.valid = false;
        output.source = et3_vision_interface::FusionTarget::SOURCE_NONE;

        Eigen::Vector2d position = Eigen::Vector2d::Zero();
        Eigen::Vector2d velocity = Eigen::Vector2d::Zero();
        double observation_time = 0.0;
        double horizon = 0.0;
        if (radio_valid) {
            // 无线电在有效期内直接使用最新位置；速度只用于调试和报告预测。
            output.source = et3_vision_interface::FusionTarget::SOURCE_RADIO;
            position = target.radio.position;
            observation_time = target.radio.observation_time_seconds;
            if (target.radio_filter) target.radio_filter->get_motion_state(position, velocity);
            if (parameters_.radio_uses_latest_measurement_directly) {
                position = target.radio.position;
                horizon = 0.0;
            } else {
                horizon = parameters_.prediction_horizon_seconds;
            }
            output.valid = true;
        } else {
            const bool has_camera = camera_valid;
            const bool has_lidar = lidar_valid;
            if (has_camera || has_lidar) {
                output.source = has_camera && has_lidar
                                    ? et3_vision_interface::FusionTarget::SOURCE_CAMERA_LIDAR
                                    : (has_camera ? et3_vision_interface::FusionTarget::SOURCE_CAMERA
                                                  : et3_vision_interface::FusionTarget::SOURCE_LIDAR);
                observation_time = std::max(
                    has_camera ? target.camera.observation_time_seconds : 0.0,
                    has_lidar ? target.lidar.observation_time_seconds : 0.0);
                if (target.vision_filter) {
                    target.vision_filter->get_motion_state(position, velocity);
                    horizon = parameters_.prediction_horizon_seconds;
                } else {
                    position = has_lidar ? target.lidar.position : target.camera.position;
                }
                output.valid = true;
            }
        }

        if (output.valid) {
            position += velocity * horizon;
            output.x_m = static_cast<float>(position.x());
            output.y_m = static_cast<float>(position.y());
            output.velocity_x_mps = static_cast<float>(velocity.x());
            output.velocity_y_mps = static_cast<float>(velocity.y());
            output.observation_age_seconds =
                static_cast<float>(message_age_seconds(observation_time, now_seconds));
            target.last_source = output.source;
            target.last_output_time_seconds = now_seconds;
        }
        result.targets.push_back(output);
    }
    const auto finished = ros::SteadyTime::now();
    fusion_publisher_.publish(result);
    if ((finished - last_report_).toSec() >= 1.0) {
        last_report_ = finished;
        static const char* sources[] = {"none", "radio", "cam+lidar", "camera", "lidar"};
        std::ostringstream details;
        details << std::fixed << std::setprecision(2);
        int valid = 0;
        for (const auto& target : result.targets) {
            if (!target.valid) continue;
            ++valid;
            details << "  #" << int(target.target_id) << " " << sources[target.source]
                    << " (" << target.x_m << ", " << target.y_m << ") m"
                    << " age=" << target.observation_age_seconds * 1000 << " ms";
        }
        ROS_INFO("[FUSION] valid=%d/12 estimate=%.3f ms%s", valid,
                 (finished - started).toSec() * 1000, details.str().c_str());
    }
    publish_markers(result, now);
}

}  // namespace et3_fusion

int main(int argc, char** argv) {
    ros::init(argc, argv, "fusion");
    ros::NodeHandle node_handle;
    ros::NodeHandle private_handle("~");
    try {
        et3_fusion::FusionNode node(node_handle, private_handle);
        ros::spin();
    } catch (const std::exception& error) {
        ROS_FATAL_STREAM("fusion 初始化失败: " << error.what());
        return 1;
    }
    return 0;
}
