#pragma once

#include <algorithm>
#include <cmath>
#include <string>
#include <opencv2/core.hpp>

inline bool has_usable_projection_quality(const cv::FileStorage& profile) {
    std::string source;
    profile["source"] >> source;
    if (source != "lidar_hand_eye") return true;

    // Match the limits used by scripts/camera_lidar_calibration.py.
    const struct { const char* name; double maximum; } limits[] = {
        {"consistency_translation_rms_m", 0.05},
        {"consistency_rotation_rms_deg", 2.0},
        {"split_translation_difference_m", 0.10},
        {"split_rotation_difference_deg", 5.0},
    };
    for (const auto& limit : limits) {
        const auto node = profile[limit.name];
        if (!node.isInt() && !node.isReal()) return false;
        const double value = node.real();
        if (!std::isfinite(value) || value < 0.0 || value > limit.maximum) return false;
    }
    return true;
}

// Optical ray in map coordinates: p_map = camera_origin + depth * ray_dir.
// A finite intersection behind the camera is not a valid observation.
inline const char* project_ground(const cv::Point2f& pixel, double height,
                                  const cv::Mat& ray_matrix, const cv::Mat& offset,
                                  cv::Point2f& position, double* optical_depth = nullptr) {
    const cv::Mat ray = ray_matrix * cv::Mat(cv::Vec3d(pixel.x, pixel.y, 1.0));
    const double z = ray.at<double>(2);
    if (!std::isfinite(z)) return "invalid_ray";
    if (std::abs(z) < 1e-8) return "parallel_to_plane";
    const double depth = (height + offset.at<double>(2)) / z;
    if (!std::isfinite(depth)) return "invalid_ray";
    if (depth <= 0) return "behind_camera";
    if (optical_depth) *optical_depth = depth;
    position = cv::Point2f(depth * ray.at<double>(0) - offset.at<double>(0),
                           depth * ray.at<double>(1) - offset.at<double>(1));
    return std::isfinite(position.x) && std::isfinite(position.y) ? "ok" : "invalid_ray";
}

// The bottom edge usually lies on the near side of a vehicle. Estimate its
// footprint centre along the horizontal bearing, retaining the raw image anchor.
inline cv::Point2f footprint_center(cv::Point2f contact, const cv::Rect2f& box,
                                    cv::Size image, const cv::Mat& offset,
                                    double height, double meters_per_pixel,
                                    double width_ratio) {
    if (!(box.x > 0 && box.y > 0 && box.width > 0 && box.height > 0 &&
          box.br().x < image.width - 1 && box.br().y < image.height - 1 &&
          -offset.at<double>(2) > height)) return contact;
    const double width = box.width * meters_per_pixel;
    const cv::Point2d bearing(contact.x + offset.at<double>(0), contact.y + offset.at<double>(1));
    const double range = cv::norm(bearing);
    // Reject implausible scales, near-vertical views and degenerate rays.
    if (!(width >= 0.2 && width <= 0.8 && range > width &&
          std::isfinite(range) && std::isfinite(width_ratio) && width_ratio > 0)) return contact;
    const double shift = std::min(0.40, width * width_ratio);
    return contact + cv::Point2f(bearing * (shift / range));
}
