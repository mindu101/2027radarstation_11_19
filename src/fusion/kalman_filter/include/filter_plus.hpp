// 来源：T-DT_Radar/src/fusion/kalman_filter/include/filter_plus.h。
// 原实现用 ceres::Jet 自动求导通用 EKF；本工程是 ROS 1 且容器没有 ceres，因此保留同一套
// [x, vx, y, vy] 恒速模型、相同的 Q/R 形式和 T-DT 的接口语义，把状态转移和量测矩阵写成
// 解析形式。行为差异仅在数值求导改为解析求导，滤波公式未改。
#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <vector>

#include <Eigen/Dense>

namespace et3_fusion {

constexpr int kStateDim = 4;
constexpr int kMeasurementDim = 2;

// 通用恒速模型卡尔曼滤波器，对应 T-DT 的 generalEKF<4, 2>。
class ConstantVelocityFilter {
public:
    using State = Eigen::Matrix<double, kStateDim, 1>;
    using StateCovariance = Eigen::Matrix<double, kStateDim, kStateDim>;
    using Measurement = Eigen::Matrix<double, kMeasurementDim, 1>;
    using MeasurementCovariance = Eigen::Matrix<double, kMeasurementDim, kMeasurementDim>;

    void init(const Eigen::Vector2d& position, const StateCovariance& initial_covariance) {
        state_.setZero();
        state_(0) = position.x();
        state_(2) = position.y();
        prior_state_ = state_;
        covariance_ = initial_covariance;
    }

    // F = [[1, dt, 0, 0], [0, 1, 0, 0], [0, 0, 1, dt], [0, 0, 0, 1]]。
    void predict(double dt, const StateCovariance& process_noise) {
        StateCovariance transition = StateCovariance::Identity();
        transition(0, 1) = dt;
        transition(2, 3) = dt;
        prior_state_ = transition * state_;
        covariance_ = transition * covariance_ * transition.transpose() + process_noise;
    }

    // H 只观测位置分量 x 和 y，对应 T-DT 的 measureFunction。
    void update(const Eigen::Vector2d& measurement, const MeasurementCovariance& measurement_noise) {
        Eigen::Matrix<double, kMeasurementDim, kStateDim> observation =
            Eigen::Matrix<double, kMeasurementDim, kStateDim>::Zero();
        observation(0, 0) = 1.0;
        observation(1, 2) = 1.0;
        const Eigen::Matrix2d innovation_covariance =
            observation * covariance_ * observation.transpose() + measurement_noise;
        const Eigen::Matrix<double, kStateDim, kMeasurementDim> gain =
            covariance_ * observation.transpose() * innovation_covariance.inverse();
        const Measurement residual = measurement - observation * prior_state_;
        state_ = prior_state_ + gain * residual;
        covariance_ = (StateCovariance::Identity() - gain * observation) * covariance_;
    }

    // 没有量测时只把先验写回状态，供下一次预测使用；不把预测点当虚假量测。
    void commit_prediction() { state_ = prior_state_; }

    const State& state() const { return state_; }
    const State& prior_state() const { return prior_state_; }

private:
    State state_ = State::Zero();
    State prior_state_ = State::Zero();
    StateCovariance covariance_ = StateCovariance::Zero();
};

// 对应 T-DT 的 Kalman_filter_plus：保存最近测量时间、历史点和滤波状态。
// 与参考实现的差别：时间统一用秒（ROS 时间或测试时间），不再依赖 steady_clock，
// 便于回放和集成测试复现。
class TargetFilter {
public:
    struct Parameters {
        double process_noise_position = 10.0;      // Q 中位置项系数，单位 m^2/s
        double process_noise_velocity = 100.0;     // Q 中速度项系数，单位 (m/s)^2/s
        double initial_position_variance = 1.0;    // m^2
        double initial_velocity_variance = 9.0;    // (m/s)^2
        double measurement_variance = 1.0;         // m^2
        double maximum_prediction_interval_seconds = 0.5;
        int history_length = 20;
    };

    TargetFilter(const Eigen::Vector2d& position, double observation_time,
                 const Parameters& parameters)
        : parameters_(parameters),
          last_measurement_time_(observation_time),
          state_time_(observation_time),
          has_measurement_(true) {
        predict_point_ = position;
        history_.emplace_back(observation_time, position);
        Eigen::Matrix4d initial_covariance = Eigen::Matrix4d::Zero();
        initial_covariance.diagonal() << parameters.initial_position_variance,
            parameters.initial_velocity_variance, parameters.initial_position_variance,
            parameters.initial_velocity_variance;
        filter_.init(position, initial_covariance);
    }

    // 预测到指定时刻；dt 被限制在最大值以内，避免长时间断流时一步预测过远。
    void predict_to(double time) {
        const double elapsed = time - state_time_;
        const double dt = std::min(std::max(elapsed, 0.0),
                                   parameters_.maximum_prediction_interval_seconds);
        Eigen::Matrix4d process_noise = Eigen::Matrix4d::Zero();
        process_noise.diagonal() << parameters_.process_noise_position * dt,
            parameters_.process_noise_velocity * dt, parameters_.process_noise_position * dt,
            parameters_.process_noise_velocity * dt;
        filter_.predict(dt, process_noise);
        state_time_ = time;
    }

    void update(const Eigen::Vector2d& position, double observation_time,
                double measurement_variance) {
        predict_to(observation_time);
        Eigen::Matrix2d measurement_noise = Eigen::Matrix2d::Zero();
        measurement_noise.diagonal() << measurement_variance, measurement_variance;
        filter_.update(position, measurement_noise);
        predict_point_ = position;
        last_measurement_time_ = observation_time;
        has_measurement_ = true;
        state_time_ = observation_time;
        history_.emplace_back(observation_time, position);
        while (static_cast<int>(history_.size()) > parameters_.history_length) history_.pop_front();
    }

    // 漏检处理：保留上一次后验位置，只推进状态时间，不做虚假预测输出。
    void hold_last_state(double observation_time) { state_time_ = observation_time; }

    void get_motion_state(Eigen::Vector2d& position, Eigen::Vector2d& velocity) const {
        position = Eigen::Vector2d(filter_.state()(0), filter_.state()(2));
        velocity = Eigen::Vector2d(filter_.state()(1), filter_.state()(3));
    }

    double last_measurement_time() const { return last_measurement_time_; }
    double state_time() const { return state_time_; }
    bool has_measurement() const { return has_measurement_; }
    const Eigen::Vector2d& predict_point() const { return predict_point_; }
    const std::deque<std::pair<double, Eigen::Vector2d>>& history() const { return history_; }

    // 在历史点中找与给定观测时间最近的点，对应 T-DT 的 radar_match 时间窗口。
    bool nearest_history_point(double observation_time, double time_window,
                               Eigen::Vector2d& point) const {
        double best_difference = time_window;
        bool found = false;
        for (const auto& entry : history_) {
            const double difference = std::abs(entry.first - observation_time);
            if (difference <= best_difference) {
                best_difference = difference;
                point = entry.second;
                found = true;
            }
        }
        return found;
    }

    void add_target_id_vote(int target_id, int maximum_history) {
        target_id_votes_.push_back(target_id);
        while (static_cast<int>(target_id_votes_.size()) > maximum_history)
            target_id_votes_.pop_front();
        target_id_ = majority_vote();
    }

    int target_id() const { return target_id_; }

private:
    int majority_vote() const {
        int counts[12] = {0};
        for (const int id : target_id_votes_)
            if (id >= 0 && id < 12) ++counts[id];
        int best_id = -1;
        int best_count = 0;
        for (int id = 0; id < 12; ++id) {
            if (counts[id] > best_count) {
                best_count = counts[id];
                best_id = id;
            }
        }
        return best_id;
    }

    Parameters parameters_;
    ConstantVelocityFilter filter_;
    Eigen::Vector2d predict_point_ = Eigen::Vector2d::Zero();
    double last_measurement_time_ = 0.0;
    double state_time_ = 0.0;
    bool has_measurement_ = false;
    std::deque<std::pair<double, Eigen::Vector2d>> history_;
    std::deque<int> target_id_votes_;
    int target_id_ = -1;
};

}  // namespace et3_fusion
