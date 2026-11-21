// 来源：采用标准平面恒速卡尔曼模型及 Joseph 协方差更新，以 Eigen 实现。
#pragma once

#include <Eigen/Dense>

namespace et3 {

struct Kalman {
  // 恒速状态顺序为 [x, y, vx, vy]，Z 高度由跟踪节点单独保留。
  Eigen::Vector4d state = Eigen::Vector4d::Zero();
  Eigen::Matrix4d covariance = Eigen::Matrix4d::Identity();

  void predict(double elapsed_seconds, double acceleration_std) {
    if (elapsed_seconds <= 0) {
      return;
    }

    // F 将上一时刻的速度乘以时间间隔，得到两轴的位移。
    Eigen::Matrix4d transition = Eigen::Matrix4d::Identity();
    transition(0, 2) = elapsed_seconds;
    transition(1, 3) = elapsed_seconds;

    // G 将未知加速度映射到位置误差 (a·t²/2) 与速度误差 (a·t)。
    const double half_elapsed_squared = elapsed_seconds * elapsed_seconds / 2;
    Eigen::Matrix<double, 4, 2> acceleration_mapping;
    acceleration_mapping << half_elapsed_squared, 0, 0, half_elapsed_squared,
        elapsed_seconds, 0, 0, elapsed_seconds;
    const Eigen::Matrix4d process_noise = acceleration_mapping *
                                          acceleration_mapping.transpose() *
                                          acceleration_std * acceleration_std;
    const Eigen::Matrix4d propagated_covariance =
        transition * covariance * transition.transpose();

    state = transition * state;
    covariance = propagated_covariance + process_noise;
    // 对称化以抑制浮点计算带来的微小不对称。
    covariance = (covariance + covariance.transpose()).eval() * 0.5;
  }

  double squaredMahalanobisDistance(const Eigen::Vector2d &observed_position,
                                    double measurement_variance) const {
    // 雷达只观测 XY，预测位置的协方差是状态协方差的左上 2×2 子块。
    const Eigen::Matrix2d measurement_noise =
        Eigen::Matrix2d::Identity() * measurement_variance;
    const Eigen::Matrix2d innovation_covariance =
        covariance.topLeftCorner<2, 2>() + measurement_noise;
    const Eigen::Vector2d residual = observed_position - state.head<2>();
    const Eigen::Vector2d weighted_residual =
        innovation_covariance.ldlt().solve(residual);
    return residual.dot(weighted_residual);
  }

  void update(const Eigen::Vector2d &observed_position,
              double measurement_variance) {
    Eigen::Matrix<double, 2, 4> observation_matrix =
        Eigen::Matrix<double, 2, 4>::Zero();
    observation_matrix(0, 0) = 1;
    observation_matrix(1, 1) = 1;

    const Eigen::Matrix2d measurement_noise =
        Eigen::Matrix2d::Identity() * measurement_variance;
    const Eigen::Matrix2d innovation_covariance =
        observation_matrix * covariance * observation_matrix.transpose() +
        measurement_noise;
    const Eigen::Matrix<double, 4, 2> state_observation_covariance =
        covariance * observation_matrix.transpose();

    // 求解 S·Kᵀ =
    // (P·Hᵀ)ᵀ，避免显式求逆。位置和速度的相关性使位置观测也能修正速度。
    const Eigen::Matrix<double, 2, 4> gain_transposed =
        innovation_covariance.ldlt().solve(
            state_observation_covariance.transpose());
    const Eigen::Matrix<double, 4, 2> gain = gain_transposed.transpose();
    const Eigen::Vector2d residual =
        observed_position - observation_matrix * state;
    state += gain * residual;

    // Joseph 形式分别计算预测和观测误差对更新后协方差的贡献。
    const Eigen::Matrix4d correction =
        Eigen::Matrix4d::Identity() - gain * observation_matrix;
    const Eigen::Matrix4d corrected_prediction =
        correction * covariance * correction.transpose();
    const Eigen::Matrix4d observation_contribution =
        gain * measurement_noise * gain.transpose();
    covariance = corrected_prediction + observation_contribution;
    covariance = (covariance + covariance.transpose()).eval() * 0.5;
  }
};

} // namespace et3
