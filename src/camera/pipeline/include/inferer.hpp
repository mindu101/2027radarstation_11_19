// 来源：radar_station/src/inferer.h，本工程按 T-DT 目录风格重组，保留海康相机采集与检测主流程。
#ifndef _INFERER_H_
#define _INFERER_H_

#include <map>
#include <utility>
#include <chrono>
#include <cstdint>
#include <future>
#include <tuple>
#include <deque>
#include <bitset>
#include "opencv2/core.hpp"
#include "infer/trtyolo.hpp"
#include "BYTETracker.h"
#include "STrack.h"
struct model_config //Only used for onnx conversion
{
    uint32_t builder_flag; //See NvInfer.h
    const std::string car_file; //ONNX/engine path
    const std::string armor_file; //ONNX/engine path
    const char* save_ext; //.engine
    int64_t tensor_width;
    int64_t tensor_height;
    int64_t batch_size;
};
namespace rm
{
    int convert_to_trt(const struct model_config& config, size_t threads, std::bitset<8>& mode, std::string& car_engine_name, std::string& armor_engine_name);
    class inferer
    {
        // 耗时随对应的异步结果返回，不把提交下一帧的等待计入模型耗时。
        struct Prediction {
            trtyolo::DetectRes detections;
            double predict_ms;
        };
        std::deque<std::future<Prediction>> thread_pool;
        double predict_ms_ = 0;
        uint64_t dropped_ = 0;
        std::deque<cv::Mat> thread_images;              // 与 thread_pool 一一对应的输入图
        std::deque<int64_t> thread_timestamps_ms;       // 与 thread_pool 一一对应的采集时间
        cv::Mat track_image;                            // 当前结果对应的输入图，用于装甲板裁剪
        bool result_ready_ = false;
        int64_t result_timestamp_ms_ = 0;
        std::vector<std::unique_ptr<trtyolo::DetectModel>> car_model_pool;
        std::vector<std::unique_ptr<trtyolo::DetectModel>>::iterator car_it;
        std::unique_ptr<trtyolo::DetectModel> car_model;
        std::unique_ptr<trtyolo::DetectModel> armor_model;
        std::unique_ptr<trtyolo::ClassifyModel> armor_digit_model;
        float car_image_scale_ = 1.0f;
        void classify_ega_armor(const std::vector<cv::Mat>& cars, std::vector<trtyolo::DetectRes>& detections);
        std::unique_ptr<BYTETracker> tracker;

        std::map<int, std::pair<uint8_t,float>> armor_infer(const std::vector<cv::Mat>& armors, const std::vector<int>& ids, float fps);
        static void deduplicate(std::map<int,std::pair<uint8_t,float>>& tracking, const std::vector<trtyolo::DetectRes>& result, const std::vector<int>& labels, float fps=0);
    public:
        static size_t threads;
        static std::chrono::milliseconds timeout;
        std::vector<STrack> tracked;
        std::map<int,std::pair<uint8_t,float>> track_labels;
        inferer(const char* car_engine=0, bool car_BGR=true, const std::tuple<int,int,float>& image_arg=std::make_tuple(0, 0, 0), const char* armor_engine=0, bool armor_BGR=true, const char* armor_digit_engine=nullptr, float car_image_scale=1.0f);
        inferer(const inferer&)=delete; //Prevents pointer problems
        inferer& operator=(const inferer&)=delete;
        inferer(inferer&&)=default;
        inferer& operator=(inferer&&)=default;
        // timestamp_ms 是输入帧的采集时间；0 表示使用当前系统时间。
        trtyolo::DetectRes infer(const cv::Mat& img, int64_t timestamp_ms = 0);
        double predict_ms() const { return predict_ms_; }
        uint64_t dropped() const { return dropped_; }
        bool result_ready() const { return result_ready_; }
        int64_t result_timestamp_ms() const { return result_timestamp_ms_; }
        const cv::Mat& result_image() const { return track_image; }
        std::pair<const std::vector<STrack>, const std::map<int, std::pair<uint8_t, float>>> track(const trtyolo::DetectRes& inferred, std::chrono::milliseconds delay);
    };
}

#endif
