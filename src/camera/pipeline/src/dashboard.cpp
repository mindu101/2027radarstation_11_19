// 来源：radar_station/src/dashboard.cpp。保留原子写 state.json + JPEG 快照的结构，
// 检测字段改为 map 坐标、类别编号和标定有效性，便于容器桥节点稳定读取。
#include "dashboard.hpp"

#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <system_error>
#include <utility>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

DashboardPublisher::DashboardPublisher(std::string output_directory, std::string source_name,
                                       float field_width, float field_height, float car_image_scale)
    : directory_(std::move(output_directory)), source_(std::move(source_name)),
      field_width_(field_width), field_height_(field_height), car_image_scale_(car_image_scale) {
    std::filesystem::create_directories(directory_);
}

void DashboardPublisher::publish(const cv::Mat& frame, const std::vector<DashboardTarget>& targets,
                                 unsigned int latency_ms, bool calibrated,
                                 int64_t observation_timestamp_ms, const VisionMetrics& metrics) {
    if (frame.empty()) return;
    const auto now = std::chrono::steady_clock::now();
    if (last_publish_.time_since_epoch().count() && now - last_publish_ < std::chrono::milliseconds(80))
        return;
    last_publish_ = now;

    try {
        const auto next_sequence = sequence_ + 1;
        const auto frame_name = "frame-" + std::to_string(next_sequence) + ".jpg";
        const auto frame_tmp = directory_ / (frame_name + ".tmp");
        const auto state_tmp = directory_ / "state.json.tmp";
        std::vector<unsigned char> jpeg;
        cv::Mat preview;
        if (frame.cols > 1600)
            cv::resize(frame, preview,
                       cv::Size(1600, static_cast<int>(frame.rows * 1600.0 / frame.cols)));
        else
            preview = frame;
        if (!cv::imencode(".jpg", preview, jpeg, {cv::IMWRITE_JPEG_QUALITY, 82})) return;
        {
            std::ofstream file(frame_tmp, std::ios::binary);
            file.write(reinterpret_cast<const char*>(jpeg.data()), jpeg.size());
            if (!file) throw std::runtime_error("cannot write dashboard frame");
        }
        std::filesystem::rename(frame_tmp, directory_ / frame_name);

        const auto timestamp = std::chrono::duration_cast<std::chrono::milliseconds>(
                                   std::chrono::system_clock::now().time_since_epoch())
                                   .count();
        std::ostringstream json;
        json << std::fixed << std::setprecision(2);
        // timestamp_ms 是写快照的时间；observation_timestamp_ms 才是目标实际被观测到的帧时间。
        // 桥节点只用后者判断过期，避免旧目标因为反复写文件而获得新时间。
        json << "{\"sequence\":" << next_sequence << ",\"timestamp_ms\":" << timestamp
             << ",\"observation_timestamp_ms\":" << observation_timestamp_ms
             << ",\"source\":\"" << source_ << "\",\"width\":" << frame.cols
             << ",\"height\":" << frame.rows << ",\"field_width\":" << field_width_
             << ",\"field_height\":" << field_height_ << ",\"latency_ms\":" << latency_ms
             << ",\"predict_ms\":" << metrics.predict_ms
             << ",\"track_and_armor_ms\":" << metrics.track_and_armor_ms
             << ",\"projection_ms\":" << metrics.projection_ms
             << ",\"detections\":" << metrics.detections
             << ",\"dropped_total\":" << metrics.dropped
             << ",\"car_image_scale\":" << car_image_scale_
             << ",\"calibrated\":" << (calibrated ? "true" : "false") << ",\"targets\":[";
        bool first = true;
        for (const auto& target : targets) {
            if (!first) json << ',';
            first = false;
            json << "{\"track_id\":" << target.track_id << ",\"class_id\":" << target.class_id
                 << ",\"confidence\":" << target.confidence
                 << ",\"class_confidence\":" << target.class_confidence
                 << ",\"bbox\":[" << target.box.x << ',' << target.box.y << ','
                 << target.box.width << ',' << target.box.height << ']'
                 << ",\"pixel\":[" << target.pixel.x << ',' << target.pixel.y << ']'
                 << ",\"projection_status\":\"" << target.projection_status << '"'
                 << ",\"position\":";
            if (target.has_field_position && std::isfinite(target.map_position.x)
                && std::isfinite(target.map_position.y))
                json << '[' << target.map_position.x << ',' << target.map_position.y << ']';
            else
                json << "null";
            json << '}';
        }
        json << "]}";
        {
            std::ofstream file(state_tmp, std::ios::binary);
            file << json.str();
            if (!file) throw std::runtime_error("cannot write dashboard state");
        }
        std::filesystem::rename(state_tmp, directory_ / "state.json");
        sequence_ = next_sequence;
        if (now - last_report_ >= std::chrono::seconds(1)) {
            last_report_ = now;
            std::ostringstream summary;
            summary << std::fixed << std::setprecision(2)
                    << "[VISION] snapshot=" << sequence_ << " " << frame.cols << "x" << frame.rows
                    << " detections=" << metrics.detections << " tracks=" << targets.size()
                    << " dropped_total=" << metrics.dropped << " predict=" << metrics.predict_ms
                    << " ms track+armor=" << metrics.track_and_armor_ms
                    << " ms projection=" << metrics.projection_ms << " ms";
            for (const auto& target : targets) {
                summary << "  #" << target.track_id << " class=" << target.class_id
                        << " conf=" << target.confidence << " px=" << target.pixel;
                if (target.has_field_position) summary << " map=" << target.map_position << " m";
                else summary << " " << target.projection_status;
            }
            std::cerr << summary.str() << std::endl;
        }
        if (sequence_ > 24) {
            std::error_code ignored;
            std::filesystem::remove(directory_ / ("frame-" + std::to_string(sequence_ - 24) + ".jpg"),
                                    ignored);
        }
        warned_ = false;
    } catch (const std::exception& error) {
        if (!warned_) std::cerr << "Dashboard output failed: " << error.what() << std::endl;
        warned_ = true;
    }
}
