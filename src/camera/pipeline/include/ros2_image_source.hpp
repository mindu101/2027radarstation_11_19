// ROS2 图像输入：订阅 sensor_msgs/Image 或 sensor_msgs/CompressedImage，
// 转成 BGR cv::Mat 交给相机检测主流程。仅在编译时找到 rclcpp/sensor_msgs 时启用。
#ifndef ET3_ROS2_IMAGE_SOURCE_HPP
#define ET3_ROS2_IMAGE_SOURCE_HPP

#ifdef ET3_HAVE_ROS2

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>

class Ros2ImageSource {
public:
    Ros2ImageSource(const std::string& topic, const std::string& message_type,
                    const std::string& qos, const std::string& node_name = "et3_camera_source")
        : node_(std::make_shared<rclcpp::Node>(node_name)) {
        rclcpp::QoS qos_profile(10);
        if (qos == "reliable") {
            qos_profile.reliable();
        } else {
            qos_profile.best_effort();
        }
        if (message_type == "CompressedImage" || message_type == "compressed") {
            compressed_subscription_ =
                node_->create_subscription<sensor_msgs::msg::CompressedImage>(
                    topic, qos_profile,
                    [this](const sensor_msgs::msg::CompressedImage::ConstSharedPtr message) {
                        receive_compressed(message);
                    });
        } else {
            image_subscription_ = node_->create_subscription<sensor_msgs::msg::Image>(
                topic, qos_profile,
                [this](const sensor_msgs::msg::Image::ConstSharedPtr message) {
                    receive_image(message);
                });
        }
        executor_.add_node(node_);
        spinner_ = std::thread([this]() { executor_.spin(); });
        std::cerr << "ROS2 图像源: topic=" << topic << " type=" << message_type
                  << " qos=" << qos << std::endl;
    }

    ~Ros2ImageSource() {
        executor_.cancel();
        if (spinner_.joinable()) spinner_.join();
    }

    Ros2ImageSource(const Ros2ImageSource&) = delete;
    Ros2ImageSource& operator=(const Ros2ImageSource&) = delete;

    // 阻塞等待一帧比上次取走更新的图像；超时返回 false。
    bool wait(cv::Mat& image, int64_t& timestamp_ms, unsigned int timeout_ms) {
        std::unique_lock<std::mutex> lock(mutex_);
        if (!condition_.wait_for(lock, std::chrono::milliseconds(timeout_ms),
                                 [this]() { return sequence_ > consumed_; })) {
            return false;
        }
        image = latest_.clone();
        timestamp_ms = latest_timestamp_ms_;
        consumed_ = sequence_;
        return !image.empty();
    }

private:
    static int64_t now_ms() {
        return std::chrono::duration_cast<std::chrono::milliseconds>(
                   std::chrono::system_clock::now().time_since_epoch())
            .count();
    }

    static size_t channel_count(const std::string& encoding) {
        if (encoding == "rgb8" || encoding == "bgr8" ||
            encoding == "8uc3" || encoding == "8UC3") {
            return 3;
        }
        if (encoding == "rgba8" || encoding == "bgra8" ||
            encoding == "8uc4" || encoding == "8UC4") {
            return 4;
        }
        if (encoding == "mono8" || encoding == "8uc1" || encoding == "8UC1") {
            return 1;
        }
        return 0;
    }

    void receive_image(const sensor_msgs::msg::Image::ConstSharedPtr& message) {
        if (message->width == 0 || message->height == 0 || message->data.empty()) return;
        const int width = static_cast<int>(message->width);
        const int height = static_cast<int>(message->height);
        const size_t channels = channel_count(message->encoding);
        if (channels == 0) {
            RCLCPP_WARN_STREAM_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                                        "不支持的 ROS2 图像编码: " << message->encoding);
            return;
        }
        const size_t step = message->step ? message->step : width * channels;
        if (step < static_cast<size_t>(width) * channels) {
            RCLCPP_WARN_STREAM_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                                        "ROS2 图像 step 小于一行像素字节数");
            return;
        }
        cv::Mat view(height, width, CV_MAKETYPE(CV_8U, static_cast<int>(channels)),
                     const_cast<unsigned char*>(message->data.data()), step);
        cv::Mat bgr;
        if (message->encoding == "rgb8") {
            cv::cvtColor(view, bgr, cv::COLOR_RGB2BGR);
        } else if (message->encoding == "bgr8" ||
                   message->encoding == "8uc3" || message->encoding == "8UC3") {
            bgr = view.clone();
        } else if (message->encoding == "rgba8") {
            cv::cvtColor(view, bgr, cv::COLOR_RGBA2BGR);
        } else if (message->encoding == "bgra8") {
            cv::cvtColor(view, bgr, cv::COLOR_BGRA2BGR);
        } else if (message->encoding == "mono8" ||
                   message->encoding == "8uc1" || message->encoding == "8UC1") {
            cv::cvtColor(view, bgr, cv::COLOR_GRAY2BGR);
        } else {
            return;
        }
        publish_frame(std::move(bgr));
    }

    void receive_compressed(
        const sensor_msgs::msg::CompressedImage::ConstSharedPtr& message) {
        if (message->data.empty()) return;
        cv::Mat encoded(1, static_cast<int>(message->data.size()), CV_8UC1,
                        const_cast<unsigned char*>(message->data.data()));
        cv::Mat bgr = cv::imdecode(encoded, cv::IMREAD_COLOR);
        if (bgr.empty()) {
            RCLCPP_WARN_STREAM_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                                        "无法解码 ROS2 压缩图像，format=" << message->format);
            return;
        }
        publish_frame(std::move(bgr));
    }

    void publish_frame(cv::Mat image) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            latest_ = std::move(image);
            latest_timestamp_ms_ = now_ms();
            ++sequence_;
        }
        condition_.notify_one();
    }

    rclcpp::Node::SharedPtr node_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr compressed_subscription_;
    rclcpp::executors::SingleThreadedExecutor executor_;
    std::thread spinner_;
    std::mutex mutex_;
    std::condition_variable condition_;
    cv::Mat latest_;
    int64_t latest_timestamp_ms_ = 0;
    uint64_t sequence_ = 0;
    uint64_t consumed_ = 0;
};

#endif  // ET3_HAVE_ROS2
#endif  // ET3_ROS2_IMAGE_SOURCE_HPP
