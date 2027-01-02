// 来源：T-DT_Radar/src/fusion/kalman_filter/include/filter_plus.h。
// 原实现用 ceres::Jet 自动求导通用 EKF；本工程是 ROS 1 且容器没有 ceres，因此保留同一套
// [x, vx, y, vy] 恒速模型、相同的 Q/R 形式和 T-DT 的接口语义，把状态转移和量测矩阵写成
// 解析形式。使用 Joseph 协方差更新，并对延迟到达的量测按时间重放。
#pragma once

#include <algorithm>
#include <iterator>
#include <cmath>
#include <deque>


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
            innovation_covariance.ldlt().solve(observation * covariance_).transpose();
        const Measurement residual = measurement - observation * prior_state_;
        state_ = prior_state_ + gain * residual;
        const StateCovariance residual_projection = StateCovariance::Identity() - gain * observation;
        covariance_ = residual_projection * covariance_ * residual_projection.transpose()
                      + gain * measurement_noise * gain.transpose();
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
        : parameters_(parameters) {
        update(position, observation_time, parameters.measurement_variance);
    }

    // 雷达按 last_seen 计时，一般比相机晚到。保存有限的后验快照，
    // 插入迟到量测后只重算受影响的后缀；正常顺序到达只做一次更新。
    bool update(const Eigen::Vector2d& position, double stamp, double variance) {
        if (base_valid_ && stamp <= base_.stamp) return false;
        auto it = std::upper_bound(samples_.begin(), samples_.end(), stamp,
            [](double t, const Sample& sample) { return t < sample.stamp; });
        it = samples_.insert(it, Sample{stamp, position, variance, {}});
        for (; it != samples_.end(); ++it) {
            const Sample* previous = it != samples_.begin() ? &*std::prev(it)
                                      : (base_valid_ ? &base_ : nullptr);
            if (!previous || it->stamp - previous->stamp > parameters_.maximum_prediction_interval_seconds) {
                // 长时间断流后重新初始化，避免旧速度将新目标带偏。
                Eigen::Matrix4d covariance = Eigen::Matrix4d::Zero();
                const double p = std::min(parameters_.initial_position_variance, it->variance);
                const double v = parameters_.initial_velocity_variance;
                covariance.diagonal() << p, v, p, v;
                it->posterior.init(it->position, covariance);
                continue;
            }
            const double dt = it->stamp - previous->stamp;
            Eigen::Matrix4d noise = Eigen::Matrix4d::Zero();
            const double qp = parameters_.process_noise_position * dt;
            const double qv = parameters_.process_noise_velocity * dt;
            noise.diagonal() << qp, qv, qp, qv;
            it->posterior = previous->posterior;
            it->posterior.predict(dt, noise);
            it->posterior.update(it->position, Eigen::Matrix2d::Identity() * it->variance);
        }
        if (static_cast<int>(samples_.size()) > parameters_.history_length) {
            base_ = samples_.front();
            base_valid_ = true;
            samples_.pop_front();
        }
        return true;
    }

    void get_motion_state(Eigen::Vector2d& position, Eigen::Vector2d& velocity) const {
        const auto& state = samples_.back().posterior.state();
        position = Eigen::Vector2d(state(0), state(2));
        velocity = Eigen::Vector2d(state(1), state(3));
    }

    double state_time() const { return samples_.back().stamp; }

private:
    struct Sample {
        double stamp;
        Eigen::Vector2d position;
        double variance;
        ConstantVelocityFilter posterior;
    };
    Parameters parameters_;
    std::deque<Sample> samples_;
    Sample base_{};
    bool base_valid_ = false;
};

}  // namespace et3_fusion
