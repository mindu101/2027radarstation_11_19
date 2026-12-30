// 来源：radar_station/src/dashboard.h。用于把相机检测结果以原子替换的 state.json 交给
// 容器内的 ROS 桥；保留 JPEG 快照方便实验室排障，字段改为 map 坐标与类别编号。
#pragma once

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <vector>

#include <opencv2/core.hpp>

struct DashboardTarget {
    int track_id = -1;
    int class_id = -1;          // 装甲板模型的类别编号，由桥节点映射为机器人 ID
    float confidence = 0.0f;    // 车辆检测置信度
    float class_confidence = 0.0f;
    cv::Rect2f box;
    cv::Point2f pixel;
    cv::Point2f map_position;   // map 坐标系下的地面位置，单位米
    const char* projection_status = "uncalibrated";
    bool has_field_position = false;
};

struct VisionMetrics {
    double predict_ms;
    double track_and_armor_ms;
    double projection_ms;
    int detections;
    uint64_t dropped;
};

class DashboardPublisher {
public:
    DashboardPublisher(std::string output_directory, std::string source_name,
                       float field_width, float field_height, float car_image_scale = 1.0f);
    void publish(const cv::Mat& frame, const std::vector<DashboardTarget>& targets,
                 unsigned int latency_ms, bool calibrated,
                 int64_t observation_timestamp_ms, const VisionMetrics& metrics);

private:
    std::filesystem::path directory_;
    std::string source_;
    float field_width_;
    float field_height_;
    float car_image_scale_;
    uint64_t sequence_ = 0;
    std::chrono::steady_clock::time_point last_publish_{};
    std::chrono::steady_clock::time_point last_report_{};
    bool warned_ = false;
};
