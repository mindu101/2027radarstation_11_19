#include "ground_projection.hpp"

#include <iostream>
#include <limits>
#include <string_view>

int main() {
    const cv::Mat offset = (cv::Mat_<double>(3, 1) << -1, -2, -3);
    cv::Mat rays = cv::Mat::eye(3, 3, CV_64F);
    cv::Point2f point;
    // Camera origin (1,2,3), with forward rays pointing down at the floor.
    rays.at<double>(2, 2) = -1;
    if (std::string_view(project_ground({.5f, -.25f}, 0, rays, offset, point)) != "ok" ||
        cv::norm(point - cv::Point2f(2.5f, 1.25f)) > 1e-6) return 1;
    rays.at<double>(2, 2) = 1;
    if (std::string_view(project_ground({0, 0}, 0, rays, offset, point)) != "behind_camera") return 2;
    rays.at<double>(2, 2) = 0;
    if (std::string_view(project_ground({0, 0}, 0, rays, offset, point)) != "parallel_to_plane") return 3;
    rays.at<double>(2, 2) = std::numeric_limits<double>::infinity();
    if (std::string_view(project_ground({0, 0}, 0, rays, offset, point)) != "invalid_ray") return 4;
    std::cout << "Ground projection regression passed\n";
}
