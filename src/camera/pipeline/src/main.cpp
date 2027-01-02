// 来源：radar_station/src/main.cpp。保留海康相机（Aravis）采集、YOLO+ByteTrack 推理和
// PnP 反投影主流程，去掉视频文件/通用相机/串口/裁判上报/录像分支；检测结果改为写入本机
// JSON 快照，供容器内的 ROS 桥节点读取。
#include <csignal>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <memory>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "aravis/aravis.h"
#include "common.hpp"
#include "dashboard.hpp"
#include "ground_projection.hpp"
#include "inferer.hpp"
#include "ros2_image_source.hpp"

// 来源：radar_station/src/main.cpp 的全局定义；inferer 的静态成员只在原 main.cpp 中定义，
// 本工程没有单独的全局变量文件，因此在这里一并给出定义。
std::size_t rm::inferer::threads = 4;
std::chrono::milliseconds rm::inferer::timeout = std::chrono::milliseconds(0);

namespace {

volatile std::sig_atomic_t running = 1;

void handle_exit(int) { running = 0; }

template <typename T>
T read_optional(const cv::FileNode& storage, const std::string& key, const T& fallback) {
    if (storage.empty()) return fallback;
    const cv::FileNode node = storage[key];
    if (node.empty()) return fallback;
    T value{};
    node >> value;
    return value;
}

// 外参文件与本工程的标定工具共用同一约定：p_camera = R * p_map + t。
// rvec/tvec 表示 map 到相机的变换，单位与标定参考点一致（米）。
struct MapToCameraPose {
    cv::Mat rotation;
    cv::Mat translation;
    cv::Mat backproject_inverse_matrix;  // R^-1 * K^-1
    cv::Mat backproject_offset;          // R^-1 * t
    bool valid = false;
};

// camera_matrix 必须是当前实际使用的内参：使用去畸变图时传 getOptimalNewCameraMatrix 的结果，
// 否则反投影会与像素坐标不在同一相机模型下。
MapToCameraPose load_pose(const cv::FileStorage& profile, const cv::Mat& camera_matrix) {
    MapToCameraPose pose;
    cv::Mat rotation_vector;
    profile["world_rvec"] >> rotation_vector;
    profile["world_tvec"] >> pose.translation;
    if (rotation_vector.total() != 3 || pose.translation.total() != 3 ||
        camera_matrix.rows != 3 || camera_matrix.cols != 3) return pose;
    rotation_vector.convertTo(rotation_vector, CV_64F);
    pose.translation = pose.translation.reshape(1, 3);
    pose.translation.convertTo(pose.translation, CV_64F);
    cv::Mat intrinsics;
    camera_matrix.convertTo(intrinsics, CV_64F);
    if (!cv::checkRange(rotation_vector) || !cv::checkRange(pose.translation) ||
        !cv::checkRange(intrinsics)) return pose;
    cv::Mat camera_matrix_inverse;
    if (!cv::invert(intrinsics, camera_matrix_inverse)) return pose;
    cv::Rodrigues(rotation_vector, pose.rotation);
    pose.backproject_inverse_matrix = pose.rotation.t() * camera_matrix_inverse;
    pose.backproject_offset = pose.rotation.t() * pose.translation;
    pose.valid = true;
    return pose;
}

// 来源：radar_station/src/main.cpp output()。用检测框底边中点反投影到地面高度，
// 再把结果写入 DashboardPublisher；位置始终为相机实测值，不做跨帧预测。
void write_result(const cv::Mat& image,
                  const std::pair<const std::vector<STrack>,
                                  const std::map<int, std::pair<uint8_t, float>>>& result,
                  const MapToCameraPose& pose,
                  double projection_height_m,
                  const std::string& projection_point,
                  double footprint_width_ratio,
                  DashboardPublisher& dashboard,
                  unsigned int latency_ms,
                  int64_t observation_timestamp_ms, VisionMetrics metrics) {
    const auto projection_started = std::chrono::steady_clock::now();
    std::vector<DashboardTarget> targets;
    targets.reserve(result.first.size());
    for (const auto& track : result.first) {
        const cv::Point2f bottom_left(track.tlbr[0], track.tlbr[3]);
        const cv::Point2f bottom_right(track.tlbr[2], track.tlbr[3]);
        // pixel 保留原始观测锚点，footprint_center 在地面坐标中补偿车身深度。
        const cv::Point2f pixel =
            projection_point == "center"
                ? cv::Point2f((track.tlbr[0] + track.tlbr[2]) * 0.5f,
                              (track.tlbr[1] + track.tlbr[3]) * 0.5f)
                : (bottom_left + bottom_right) / 2.0f;
        DashboardTarget target;
        target.track_id = track.track_id;
        target.confidence = track.score;
        target.box = cv::Rect2f(track.tlwh[0], track.tlwh[1], track.tlwh[2], track.tlwh[3]);
        target.pixel = pixel;
        target.has_field_position = false;
        const auto armor = result.second.find(track.track_id);
        target.class_id = armor == result.second.end() ? -1 : static_cast<int>(armor->second.first);
        target.class_confidence = armor == result.second.end() ? 0.0f : armor->second.second;
        if (pose.valid) {
            double depth = 0;
            target.projection_status = project_ground(
                pixel, projection_height_m, pose.backproject_inverse_matrix,
                pose.backproject_offset, target.map_position, &depth);
            target.has_field_position = std::string_view(target.projection_status) == "ok";
            if (target.has_field_position && projection_point == "footprint_center") {
                // R is orthonormal, so ||R^T K^-1 e_x|| = 1 / fx.
                const double scale = depth * cv::norm(pose.backproject_inverse_matrix.col(0));
                target.map_position = footprint_center(target.map_position, target.box, image.size(),
                    pose.backproject_offset, projection_height_m, scale, footprint_width_ratio);
            }
        }
        targets.push_back(target);
    }
    metrics.projection_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - projection_started).count();
    dashboard.publish(image, targets, latency_ms, pose.valid, observation_timestamp_ms, metrics);
}

void apply_camera_settings(camera::camera& cam, const cv::FileNode& settings) {
    const std::string pixel_format = read_optional<std::string>(settings, "pixel_format", "");
    if (!pixel_format.empty()) cam.set("PixelFormat", pixel_format.c_str());
    cam.set("TriggerMode", static_cast<uint64_t>(0));
    const double frame_rate = read_optional<double>(settings, "frame_rate_hz", 0.0);
    if (frame_rate != 0.0) {
        cam.set("AcquisitionFrameRateEnable", frame_rate > 0.0);
        if (frame_rate > 0.0) cam.set("AcquisitionFrameRate", frame_rate);
    }
    const double exposure = read_optional<double>(settings, "exposure_microseconds", 0.0);
    if (exposure != 0.0) {
        cam.set("ExposureAuto", static_cast<uint64_t>(exposure < 0.0 ? 2 : 0));
        if (exposure > 0.0) cam.set("ExposureTime", exposure);
    }
    const double gain = read_optional<double>(settings, "gain_db", 0.0);
    if (gain != 0.0) {
        cam.set("GainAuto", static_cast<uint64_t>(gain < 0.0 ? 2 : 0));
        if (gain > 0.0) {
            cam.set("Gain", gain);
            cam.set("GainRaw", gain);
        }
    }
}

std::pair<int, int> camera_dimensions(camera::camera& cam) {
    return {static_cast<int>(std::get<int64_t>(cam.get(camera::INT, "Width"))),
            static_cast<int>(std::get<int64_t>(cam.get(camera::INT, "Height")))};
}

}  // namespace

int main(int argc, char** argv) {
    const std::string config_path = argc > 1 ? argv[1] : "config/camera_pipeline.yaml";
    cv::FileStorage config(config_path, cv::FileStorage::READ);
    if (!config.isOpened()) {
        std::cerr << "无法打开相机流程配置: " << config_path << std::endl;
        return 1;
    }
    const cv::FileNode camera_settings = config["camera"];
    const cv::FileNode model_settings = config["models"];
    const cv::FileNode output_settings = config["output"];
    const cv::FileNode calibration_settings = config["calibration"];

    std::string profile_path;
    calibration_settings["profile"] >> profile_path;
    cv::FileStorage profile;
    if (!profile_path.empty()) profile.open(profile_path, cv::FileStorage::READ);
    if (!profile.isOpened()) {
        std::cerr << "警告：无法读取标定文件 " << profile_path << "，仅输出检测框." << std::endl;
    }

    cv::Mat camera_matrix;
    cv::Mat distortion_coefficients;
    profile["camera_matrix"] >> camera_matrix;
    if (!profile["distortion_coefficients"].empty())
        profile["distortion_coefficients"] >> distortion_coefficients;
    else
        profile["dist_coeffs"] >> distortion_coefficients;
    const bool projection_allowed = profile.isOpened() && has_usable_projection_quality(profile);
    if (profile.isOpened() && !projection_allowed)
        std::cerr << "警告：手眼外参没有通过质量校验，仅输出检测框." << std::endl;
    MapToCameraPose pose = projection_allowed ? load_pose(profile, camera_matrix) : MapToCameraPose{};
    if (!pose.valid) std::cerr << "警告：缺少 map 到相机的有效外参，融合位置不可用." << std::endl;

    const std::string model_directory = read_optional<std::string>(model_settings, "directory", "");
    const std::string car_file = read_optional<std::string>(model_settings, "car", "car.onnx");
    const std::string armor_file = read_optional<std::string>(model_settings, "armor", "armor.onnx");
    const bool use_car = read_optional<int>(model_settings, "use_car", 1) != 0;
    const bool use_armor = read_optional<int>(model_settings, "use_armor", 1) != 0;
    const bool use_engine = read_optional<int>(model_settings, "use_engine", 1) != 0;
    const int armor_batch = read_optional<int>(model_settings, "armor_batch", -6);
    const int tensor_width = read_optional<int>(model_settings, "tensor_width", 640);
    const int tensor_height = read_optional<int>(model_settings, "tensor_height", 640);
    const float car_image_scale = read_optional<float>(model_settings, "car_image_scale", 1.0f);
    if (!std::isfinite(car_image_scale) || car_image_scale <= 0.0f || car_image_scale > 1.0f) {
        std::cerr << "models.car_image_scale 必须大于 0 且小于等于 1." << std::endl;
        return 1;
    }
    const int threads = read_optional<int>(model_settings, "threads", 4);
    const int builder_flags = read_optional<int>(model_settings, "builder_flags", 1033);

    const auto armor_profile = read_optional<std::string>(model_settings, "armor_profile", "legacy");
    if (armor_profile != "legacy" && armor_profile != "ega") {
        std::cerr << "models.armor_profile 只能是 legacy 或 ega." << std::endl;
        return 1;
    }

    auto model_path = [&](const std::string& name) {
        return model_directory.empty() ? name : (model_directory + "/" + name);
    };
    std::string car_engine = model_path(car_file);
    std::string armor_engine = model_path(armor_file);
    if (use_engine) {
        car_engine = model_path(read_optional<std::string>(model_settings, "car_engine", "car.engine"));
        armor_engine = model_path(read_optional<std::string>(model_settings, "armor_engine", "armor.engine"));
        struct model_config conversion{static_cast<uint32_t>(builder_flags), model_path(car_file), model_path(armor_file),
                                       ".engine", tensor_width, tensor_height, armor_batch};
        std::bitset<8> mode;
        mode[MODE_USE_CAR] = use_car;
        mode[MODE_USE_ARMOR] = use_armor && use_car && armor_profile == "legacy";
        std::string built_car;
        std::string built_armor;
        if (conversion.save_ext != nullptr) {
            const int status = rm::convert_to_trt(conversion, threads > 0 ? threads : 4, mode,
                                                 built_car, built_armor);
            if (!built_car.empty()) car_engine = built_car;
            if (!built_armor.empty()) armor_engine = built_armor;
            if (status >= 0) return status;
        }
    }

    // 车辆和装甲板阶段分别选用模型；各引擎保留自己的输入尺寸。
    const auto car_profile = read_optional<std::string>(model_settings, "car_profile", "legacy");
    if (car_profile != "legacy" && car_profile != "tdt" && car_profile != "ega") {
        std::cerr << "models.car_profile 只能是 legacy、tdt 或 ega." << std::endl;
        return 1;
    }
    if (use_car && car_profile != "legacy") {
        const auto selected_engine = model_path(car_profile + "_car.engine");
        if (file_readable(selected_engine.c_str())) {
            car_engine = selected_engine;
            std::cerr << "车辆检测模型: " << (car_profile == "ega" ? "EGA" : "T-DT")
                      << " (1280x1280) " << car_engine << std::endl;
        } else if (car_profile == "ega") {
            std::cerr << "未找到 " << selected_engine
                      << "；请生成 EGA 引擎或显式切换 models.car_profile." << std::endl;
            return 1;
        } else {
            std::cerr << "未找到 " << selected_engine
                      << "，使用旧车辆模型；可运行 scripts/prepare-tdt-car-model.py 生成." << std::endl;
        }
    }
    std::cerr << "车辆检测画面缩放: " << car_image_scale
              << "（居中补边；检测框会映射回原图坐标）" << std::endl;

    std::string armor_digit_engine;
    if (use_car && use_armor && armor_profile == "ega") {
        armor_engine = model_path("ega_armor.engine");
        armor_digit_engine = model_path("ega_digit.engine");
        if (!file_readable(armor_engine.c_str()) || !file_readable(armor_digit_engine.c_str())) {
            std::cerr << "缺少 EGA 装甲板检测或数字识别引擎；请运行 scripts/prepare-ega-armor-model.py"
                      << "，或显式切换 models.armor_profile." << std::endl;
            return 1;
        }
        std::cerr << "装甲板识别模型: EGA (192x192 + MobileNetV2 64x64)" << std::endl;
    }

    std::string output_directory;
    output_settings["directory"] >> output_directory;
    if (output_directory.empty()) output_directory = "../.logs/camera";
    const float field_width = read_optional<float>(output_settings, "field_width_m", 28.0f);
    const float field_height = read_optional<float>(output_settings, "field_height_m", 15.0f);
    const double projection_height = read_optional<double>(output_settings, "projection_height_m", 0.0);
    const std::string projection_point =
        read_optional<std::string>(output_settings, "projection_point", "bottom_center");
    if (projection_point != "bottom_center" && projection_point != "center" &&
        projection_point != "footprint_center") {
        std::cerr << "output.projection_point 只能是 bottom_center、center 或 footprint_center" << std::endl;
        return 1;
    }
    const double footprint_width_ratio =
        read_optional<double>(output_settings, "footprint_width_ratio", 0.65);
    if (projection_point == "footprint_center" &&
        !(footprint_width_ratio >= 0 && footprint_width_ratio <= 1)) {
        std::cerr << "output.footprint_width_ratio 必须在 [0, 1] 内" << std::endl;
        return 1;
    }
    const unsigned int wait_timeout_ms = read_optional<int>(camera_settings, "wait_timeout_ms", 2);
    // 图像源：aravis 为宿主机海康相机，ros2 为订阅 ROS2 图像话题。
    const std::string image_source =
        read_optional<std::string>(camera_settings, "source", "aravis");
    const std::string ros2_topic =
        read_optional<std::string>(camera_settings, "ros2_topic", "/camera_lidarstation");
    const std::string ros2_message_type =
        read_optional<std::string>(camera_settings, "ros2_message_type", "Image");
    const std::string ros2_qos =
        read_optional<std::string>(camera_settings, "ros2_qos", "best_effort");
    const unsigned int ros2_wait_timeout_ms =
        read_optional<int>(camera_settings, "ros2_wait_timeout_ms", 1000);
    const bool use_ros2 = image_source == "ros2";

    std::unique_ptr<camera::aravis> camera_handle;
#ifdef ET3_HAVE_ROS2
    std::unique_ptr<Ros2ImageSource> ros2_source;
#endif
    cv::Mat first_image;
    int64_t first_timestamp_ms = 0;
    int width = 0;
    int height = 0;

    if (use_ros2) {
#ifdef ET3_HAVE_ROS2
        rclcpp::init(argc, argv);
        ros2_source = std::make_unique<Ros2ImageSource>(ros2_topic, ros2_message_type, ros2_qos);
        if (!ros2_source->wait(first_image, first_timestamp_ms, ros2_wait_timeout_ms)) {
            std::cerr << "ROS2 图像话题 " << ros2_topic << " 在 " << ros2_wait_timeout_ms
                      << " ms 内没有收到图像." << std::endl;
            rclcpp::shutdown();
            return 2;
        }
        width = first_image.cols;
        height = first_image.rows;
#else
        std::cerr << "相机流程未编译 ROS2 支持，无法使用 camera.source=ros2；"
                     "请安装 rclcpp/sensor_msgs 后重新编译." << std::endl;
        return 2;
#endif
    } else if (image_source == "aravis") {
        // serial_number 为空时按索引打开。
        std::string serial_number;
        camera_settings["serial_number"] >> serial_number;
        const int camera_index = read_optional<int>(camera_settings, "index", 0);
        camera_handle = std::make_unique<camera::aravis>();
        // 设备暂时未插或权限不足时 aravis::open 会抛异常；这里必须捕获后重试，
        // 否则启动脚本只能看到一个已经崩溃的进程。
        while (!camera_handle->isopened()) {
            try {
                if (serial_number.empty())
                    camera_handle->open(static_cast<size_t>(camera_index));
                else
                    camera_handle->open(serial_number.c_str());
            } catch (const std::exception& error) {
                std::cerr << "无法打开海康相机：" << error.what() << "，1 秒后重试." << std::endl;
            }
            if (!camera_handle->isopened())
                std::this_thread::sleep_for(std::chrono::seconds(1));
        }
        apply_camera_settings(*camera_handle, camera_settings);
        std::cerr << "相机句柄: " << camera_handle->get_handle() << std::endl;
        const auto dimensions = camera_dimensions(*camera_handle);
        width = dimensions.first;
        height = dimensions.second;
        if (width <= 0 || height <= 0) {
            std::cerr << "无法读取相机分辨率." << std::endl;
            return 2;
        }
    } else {
        std::cerr << "camera.source 只能是 aravis 或 ros2." << std::endl;
        return 2;
    }

    cv::Mat undistort_map_x;
    cv::Mat undistort_map_y;
    const bool rotate_180 = use_ros2 && read_optional<int>(camera_settings, "rotate_180", 0) != 0;
    if (!camera_matrix.empty() && !distortion_coefficients.empty()) {
        const cv::Size image_size(width, height);
        const cv::Mat new_camera_matrix = cv::getOptimalNewCameraMatrix(
            camera_matrix, distortion_coefficients, image_size, 1);
        cv::initUndistortRectifyMap(camera_matrix, distortion_coefficients, cv::Mat(),
                                    new_camera_matrix, image_size, CV_32FC2,
                                    undistort_map_x, undistort_map_y);
        camera_matrix = new_camera_matrix;
        if (projection_allowed) pose = load_pose(profile, camera_matrix);
    }
    if (rotate_180) {
        if (camera_matrix.empty()) {
            std::cerr << "警告：camera.rotate_180 已开启，但没有相机内参，无法调整主点." << std::endl;
        } else {
            // 标定采用去畸变后旋转 180° 的图像坐标，等价于相机绕光轴转 180°。
            // 主点随之镜像，外参必须按倒装相机的约定写入（见 camera_lidar_calibration.py apply --camera-rotate-180）。
            camera_matrix.at<double>(0, 2) = width - 1 - camera_matrix.at<double>(0, 2);
            camera_matrix.at<double>(1, 2) = height - 1 - camera_matrix.at<double>(1, 2);
            if (projection_allowed) pose = load_pose(profile, camera_matrix);
        }
    }

    if (pose.valid) {
        const double camera_z = -pose.backproject_offset.at<double>(2);
        std::cerr << "Map camera Z: " << camera_z
                  << " m; projection plane Z: " << projection_height << " m." << std::endl;
        if (camera_z <= projection_height) {
            std::cerr << "警告：相机位于投影平面或其下方，请核对当前地图外参和 projection_height_m." << std::endl;
        }
    }
    DashboardPublisher dashboard(output_directory, "camera", field_width, field_height, car_image_scale);
    rm::inferer::threads = threads > 0 ? static_cast<size_t>(threads)
                                       : std::thread::hardware_concurrency();
    rm::inferer::timeout = std::chrono::milliseconds(wait_timeout_ms);
    const std::tuple<int, int, float> image_arg(width, height,
                                                 read_optional<double>(camera_settings, "frame_rate_hz", 30.0));
    rm::inferer inferer(use_car ? car_engine.c_str() : nullptr, true, image_arg,
                        use_armor ? armor_engine.c_str() : nullptr, true,
                        armor_digit_engine.empty() ? nullptr : armor_digit_engine.c_str(), car_image_scale);

    if (signal(SIGINT, handle_exit) == SIG_ERR || signal(SIGTERM, handle_exit) == SIG_ERR) {
        std::cerr << "信号注册失败." << std::endl;
        return 2;
    }
    // aravis::start() 返回 0 表示成功、非 0 表示失败，与参考工程 start_camera 的语义一致。
    if (camera_handle && camera_handle->start() != 0) {
        std::cerr << "相机启动失败 [" << (camera::aravis::last_error ? camera::aravis::last_error->code : 0)
                  << "]" << std::endl;
        return 2;
    }

    std::pair<std::vector<STrack>, std::map<int, std::pair<uint8_t, float>>> result;
    int64_t last_observation_timestamp_ms = 0;
    auto last_result = std::chrono::steady_clock::now();
    auto previous_frame = std::chrono::steady_clock::now();
    std::string bayer_conversion;
    camera_settings["bayer_conversion"] >> bayer_conversion;
    // OpenCV 的 Bayer*2BGR 常量命名与 CFA 的角点标签容易混淆：
    // 对应输入 CFA 时要使用相反的排列名，否则红、蓝通道会互换。
    const int bayer_code = bayer_conversion == "BayerRG" ? cv::COLOR_BayerBG2BGR
                           : bayer_conversion == "BayerGR" ? cv::COLOR_BayerGB2BGR
                           : bayer_conversion == "BayerGB" ? cv::COLOR_BayerGR2BGR
                                                            : cv::COLOR_BayerRG2BGR;
    bool first_frame_pending = !first_image.empty();
    auto timeout_report = previous_frame;
    unsigned timeouts = 0;
    const auto report_timeout = [&]() {
        ++timeouts;
        const auto now = std::chrono::steady_clock::now();
        if (now - timeout_report >= std::chrono::seconds(1)) {
            std::cerr << "[VISION] " << (use_ros2 ? "ROS2 图像" : "相机取帧")
                      << "超时 × " << timeouts << std::endl;
            timeouts = 0;
            timeout_report = now;
        }
    };
    while (running) {
        cv::Mat image;
        if (first_frame_pending) {
            image = std::move(first_image);
            first_frame_pending = false;
            std::cerr << "ROS2 首帧: " << image.cols << "x" << image.rows
                      << " timestamp " << first_timestamp_ms << std::endl;
        } else if (use_ros2) {
#ifdef ET3_HAVE_ROS2
            int64_t image_timestamp_ms = 0;
            if (!ros2_source->wait(image, image_timestamp_ms, ros2_wait_timeout_ms)) {
                report_timeout();
                continue;
            }
#else
            std::cerr << "相机流程未编译 ROS2 支持." << std::endl;
            break;
#endif
        } else {
            const auto [raw, timestamp] = grabMatTime(*camera_handle, wait_timeout_ms);
            if (raw.empty()) {
                report_timeout();
                continue;
            }
            cv::cvtColor(raw, image, bayer_code);
        }
        if (!undistort_map_x.empty()) {
            cv::Mat undistorted;
            cv::remap(image, undistorted, undistort_map_x, undistort_map_y, cv::INTER_LINEAR);
            image = std::move(undistorted);
        }
        if (rotate_180) {
            cv::Mat rotated;
            cv::rotate(image, rotated, cv::ROTATE_180);
            image = std::move(rotated);
        }
        const auto now = std::chrono::steady_clock::now();
        const auto frame_delta = std::chrono::duration_cast<std::chrono::milliseconds>(now - previous_frame);
        previous_frame = now;
        // 用抓帧时的系统时间作为该帧观测时间，而不是写文件时间。
        const int64_t frame_timestamp_ms =
            std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::system_clock::now().time_since_epoch()).count();
        const trtyolo::DetectRes inferred = inferer.infer(image, frame_timestamp_ms);
        if (inferer.result_ready()) {
            // 空结果也要交给跟踪器处理漏检；只有真正拿到目标时才推进观测时间。
            const auto tracking_started = std::chrono::steady_clock::now();
            result = inferer.track(inferred, frame_delta);
            const double tracking_ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - tracking_started).count();
            if (inferred.num > 0) {
                last_observation_timestamp_ms = inferer.result_timestamp_ms();
                last_result = now;
            }
            // 异步推理的框对应队列中出队的旧帧。必须把框画回这张原始帧，
            // 不能叠到本轮刚采集的 image 上，否则相机/目标运动时会出现位置偏移。
            const cv::Mat& result_image = inferer.result_image();
            const auto latency = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_result);
            write_result(result_image, result, pose, projection_height, projection_point,
                         footprint_width_ratio, dashboard,
                         static_cast<unsigned int>(latency.count()), last_observation_timestamp_ms,
                         {inferer.predict_ms(), tracking_ms, 0, static_cast<int>(inferred.num), inferer.dropped()});
        }
    }
    if (camera_handle) camera_handle->stop();
#ifdef ET3_HAVE_ROS2
    if (ros2_source) {
        rclcpp::shutdown();
        ros2_source.reset();
    }
#endif
    std::cout << "相机流程已停止." << std::endl;
    return 0;
}
