#pragma once

#include <cmath>
#include <opencv2/core.hpp>

// Optical ray in map coordinates: p_map = camera_origin + depth * ray_dir.
// A finite intersection behind the camera is not a valid observation.
inline const char* project_ground(const cv::Point2f& pixel, double height,
                                  const cv::Mat& ray_matrix, const cv::Mat& offset,
                                  cv::Point2f& position) {
    const cv::Mat ray = ray_matrix * cv::Mat(cv::Vec3d(pixel.x, pixel.y, 1.0));
    const double z = ray.at<double>(2);
    if (!std::isfinite(z)) return "invalid_ray";
    if (std::abs(z) < 1e-8) return "parallel_to_plane";
    const double depth = (height + offset.at<double>(2)) / z;
    if (!std::isfinite(depth)) return "invalid_ray";
    if (depth <= 0) return "behind_camera";
    position = cv::Point2f(depth * ray.at<double>(0) - offset.at<double>(0),
                           depth * ray.at<double>(1) - offset.at<double>(1));
    return std::isfinite(position.x) && std::isfinite(position.y) ? "ok" : "invalid_ray";
}
