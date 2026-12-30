// 来源：radar_station/src/inferer.cpp，本工程按 T-DT 目录风格重组，保留海康相机采集与检测主流程。
#include "inferer.hpp"
#include "common.hpp"
#include "convert.h"
#include <iostream>
#include <tuple>
#include <utility>
#include <chrono>
#include <cmath>
#include <future>
#include <vector>
#include <algorithm>
#include <deque>
#include <map>
#include <filesystem>
#include "opencv2/core.hpp"
#include "opencv2/imgproc.hpp"
#include "infer/trtyolo.hpp"
#include "BYTETracker.h"
#include "STrack.h"
namespace rm
{
    int convert_to_trt(const struct model_config& config, size_t threads, std::bitset<8>& mode, std::string& car_engine, std::string& armor_engine)
    {
        auto car_path=std::filesystem::path(config.car_file);
        auto armor_path=std::filesystem::path(config.armor_file);
        car_path.replace_extension(config.save_ext);
        armor_path.replace_extension(config.save_ext);
        car_engine=car_path.string();
        armor_engine=armor_path.string();
        if(mode.none()||mode[MODE_USE_CAR]&&!file_readable(car_engine.c_str()))
        {
            std::cerr<<"Generating car engine..."<<std::endl;
            if(!file_readable(config.car_file.c_str())||!convert_onnx(config.car_file.c_str(),car_engine.c_str(),config.builder_flag,threads,true,config.tensor_width,config.tensor_height,1))
            {
                std::cerr<<"Failed to convert car model"<<std::endl;
                if(mode.none())
                    return 1;
                std::cerr<<"Warning: Inference not available"<<std::endl;
                mode[MODE_USE_CAR]=0;
            }
        }
        if(mode.none()||mode[MODE_USE_ARMOR]&&!file_readable(armor_engine.c_str()))
        {
            std::cerr<<"Generating armor engine..."<<std::endl;
            if(!file_readable(config.armor_file.c_str())||!convert_onnx(config.armor_file.c_str(),armor_engine.c_str(),config.builder_flag,threads,true,config.tensor_width,config.tensor_height,config.batch_size))
            {
                std::cerr<<"Failed to convert armor model"<<std::endl;
                if(mode.none())
                    return 1;
                std::cerr<<"Warning: Inference without armor model"<<std::endl;
                mode[MODE_USE_ARMOR]=0;
            }
        }
        if(mode.none())
        {
            std::cerr<<"Convert finished, exiting."<<std::endl;
            return 0;
        }
        return -1; //Normal
    }
    inferer::inferer(const char* car_engine, bool car_BGR, const std::tuple<int,int,float>& image_arg, const char* armor_engine, bool armor_BGR, const char* armor_digit_engine, float car_image_scale)
    {
        car_image_scale_ = car_image_scale;
        if(car_engine&&car_engine[0])
        {
            trtyolo::InferOption car_option;
            if(car_BGR)
                car_option.enableSwapRB(); //Inference uses RGB
            if(std::get<0>(image_arg)&&std::get<1>(image_arg))
                car_option.setInputDimensions(std::get<1>(image_arg), std::get<0>(image_arg)); //Bug?
            car_model=std::make_unique<trtyolo::DetectModel>(car_engine, car_option);
        }
        car_it=car_model_pool.begin();
        // 相机配置 frame_rate_hz=0 表示沿用相机设置，此时原实现不会创建 tracker，
        // 一旦有检测或空结果就会解引用空指针。这里始终创建，并用 30 作为默认缓冲区参数。
        const float tracker_fps = std::get<2>(image_arg) > 0 ? std::get<2>(image_arg) : 30.0f;
        #ifdef NDEBUG
        tracker=std::make_unique<BYTETracker>(tracker_fps, tracker_fps, false);
        #else
        tracker=std::make_unique<BYTETracker>(tracker_fps, tracker_fps, true);
        #endif
        if(armor_engine&&armor_engine[0])
        {
            trtyolo::InferOption armor_option;
            if(armor_BGR)
                armor_option.enableSwapRB();
            armor_model=std::make_unique<trtyolo::DetectModel>(armor_engine, armor_option);
            if (armor_digit_engine) {
                trtyolo::InferOption digit_option;
                if (armor_BGR) digit_option.enableSwapRB();
                digit_option.setInputDimensions(64, 64);
                digit_option.setNormalizeParams({0.485f, 0.456f, 0.406f}, {0.229f, 0.224f, 0.225f});
                armor_digit_model = std::make_unique<trtyolo::ClassifyModel>(armor_digit_engine, digit_option);
            }
        }
    }
    void inferer::deduplicate(std::map<int,std::pair<uint8_t,float>>& tracking, const std::vector<trtyolo::DetectRes>& results, const std::vector<int>& labels, float fps)
    {
        std::vector<trtyolo::DetectRes> result=results;
        std::vector<int> ids=labels;
        std::map<uint8_t,std::pair<size_t,float>> deduplicated;
        //Deduplicate by robot id, sorted by confidence
        for(size_t i=0;i<result.size();++i)
            for(size_t j=0;j<result[i].classes.size();++j)
                if(deduplicated.count(result[i].classes[j]))
                {
                    if(deduplicated[result[i].classes[j]].second<result[i].scores[j])
                    {
                        deduplicated[result[i].classes[j]].second=result[i].scores[j];
                        std::swap(ids[i],ids[deduplicated[result[i].classes[j]].first]);
                        std::swap(result[i],result[deduplicated[result[i].classes[j]].first]);
                        --i;
                        break;
                    }
                }
                else
                {
                    deduplicated[result[i].classes[j]]=std::make_pair(i,result[i].scores[j]);
                    break;
                }
        //Decrease confidence gradually for untracked robots
        auto i=tracking.begin();
        while(i!=tracking.end())
        {
            if(std::find(ids.begin(),ids.end(),i->first)==ids.end())
            {
                i->second.second=std::min(i->second.second-0.5f/fps,1.0f);
                if(i->second.second<=0)
                {
                    i=tracking.erase(i);
                    continue;
                }
            }
            ++i;
        }
        //Update tracking result if the confidence is higher, for each robot and each tracking id
        for(auto it=deduplicated.begin();it!=deduplicated.end();++it)
        {
            bool exist=false;
            for(auto i=tracking.begin();i!=tracking.end();++i)
                if(it->first==i->second.first)
                {
                    if(it->second.second>i->second.second)
                    {
                        if(ids[it->second.first]!=i->first)
                            tracking.erase(i);
                    }
                    else
                        exist=true;
                    break;
                }
            if(!exist&&!(tracking.count(ids[it->second.first])&&tracking[ids[it->second.first]].second>=it->second.second))
                tracking[ids[it->second.first]]=std::make_pair(it->first,it->second.second);
        }
    }
    void inferer::classify_ega_armor(const std::vector<cv::Mat>& cars, std::vector<trtyolo::DetectRes>& detections)
    {
        struct Candidate { size_t car; size_t box; };
        std::vector<Candidate> candidates;
        std::vector<cv::Mat> patches;
        for (size_t i = 0; i < cars.size(); ++i) {
            const auto& car = cars[i];
            const auto& result = detections[i];
            for (size_t j = 0; j < result.boxes.size(); ++j) {
                // 灰板不代表红或蓝；现有桥无法从灰板单独确定阵营。
                if (result.classes[j] != 1 && result.classes[j] != 2) continue;
                const auto& box = result.boxes[j];
                if (!std::isfinite(box.left) || !std::isfinite(box.right) ||
                    !std::isfinite(box.top) || !std::isfinite(box.bottom)) continue;
                const int left = static_cast<int>(std::clamp(box.left, 0.0f, static_cast<float>(car.cols)));
                const int right = static_cast<int>(std::clamp(box.right, 0.0f, static_cast<float>(car.cols)));
                const int top = static_cast<int>(std::clamp(box.top, 0.0f, static_cast<float>(car.rows)));
                const int bottom = static_cast<int>(std::clamp(box.bottom, 0.0f, static_cast<float>(car.rows)));
                if (right <= left || bottom <= top) continue;
                const auto roi = car(cv::Rect(left, top, right - left, bottom - top));
                const int side = std::max(roi.cols, roi.rows);
                cv::Mat square(side, side, CV_8UC3, cv::Scalar::all(0));
                roi.copyTo(square(cv::Rect((side - roi.cols) / 2, (side - roi.rows) / 2, roi.cols, roi.rows)));
                patches.emplace_back();
                cv::resize(square, patches.back(), cv::Size(64, 64), 0, 0,
                           side > 64 ? cv::INTER_AREA : cv::INTER_LINEAR);
                candidates.push_back({i, j});
            }
        }

        struct Identity { int id; float confidence; trtyolo::Box box; };
        std::vector<std::vector<Identity>> identities(cars.size());
        for (size_t offset = 0; offset < patches.size(); ) {
            const size_t count = std::min<size_t>(armor_digit_model->batch(), patches.size() - offset);
            std::vector<trtyolo::Image> inputs;
            inputs.reserve(count);
            for (size_t j = offset; j < offset + count; ++j)
                inputs.emplace_back(patches[j].data, 64, 64);
            const auto predictions = armor_digit_model->predict(inputs);
            for (size_t j = 0; j < count; ++j) {
                const auto& prediction = predictions[j];
                if (prediction.classes.empty() || !std::isfinite(prediction.scores.front())) continue;
                const int pattern = prediction.classes.front();
                // EGA: 1/2/3/4/S/Q. Keep S as sentry (7); drop Q (outpost).
                if (pattern < 0 || pattern >= 5 || prediction.scores.front() < 0.30f) continue;
                const auto [car, box] = candidates[offset + j];
                const auto& result = detections[car];
                const float score = 0.70f * prediction.scores.front() + 0.30f * result.scores[box];
                if (!(score >= 0.55f)) continue;
                // ET3 camera_bridge expects B1..B4/B7 = 0..3/5; R1..R4/R7 = 6..9/11.
                const int id = (result.classes[box] == 1 ? 6 : 0) + (pattern == 4 ? 5 : pattern);
                identities[car].push_back({id, score, result.boxes[box]});
            }
            offset += count;
        }
        for (size_t i = 0; i < detections.size(); ++i) {
            auto& labels = identities[i];
            std::stable_sort(labels.begin(), labels.end(),
                             [](const Identity& a, const Identity& b) { return a.confidence > b.confidence; });
            trtyolo::DetectRes result{};
            for (const auto& label : labels) {
                if (std::find(result.classes.begin(), result.classes.end(), label.id) != result.classes.end()) continue;
                result.classes.push_back(label.id);
                result.scores.push_back(label.confidence);
                result.boxes.push_back(label.box);
            }
            result.num = result.classes.size();
            detections[i] = std::move(result);
        }
    }

    std::map<int, std::pair<uint8_t,float>> inferer::armor_infer(const std::vector<cv::Mat>& cars, const std::vector<int>& ids, float fps)
    {
        std::map<int,std::pair<uint8_t,float>> tracking=track_labels;
        std::vector<trtyolo::DetectRes> inferred;
        inferred.reserve(cars.size());
        for (size_t offset = 0; offset < cars.size(); ) {
            const size_t count = std::min<size_t>(armor_model->batch(), cars.size() - offset);
            std::vector<trtyolo::Image> imgs;
            imgs.reserve(count);
            for (size_t j = offset; j < offset + count; ++j)
                imgs.emplace_back(cars[j].data, cars[j].cols, cars[j].rows);
            auto batch = armor_model->predict(imgs);
            std::move(batch.begin(), batch.end(), std::back_inserter(inferred));
            offset += count;
        }
        if (armor_digit_model) classify_ega_armor(cars, inferred);
        deduplicate(tracking,inferred,ids,fps);
        return tracking;
    }
    std::pair<const std::vector<STrack>, const std::map<int, std::pair<uint8_t, float>>> inferer::track(const trtyolo::DetectRes& inferred, std::chrono::milliseconds delay)
    {
        if(!tracker)
            return std::make_pair(std::vector<STrack>(), track_labels);
        std::vector<Object> objects;
        objects.reserve(inferred.num);
        for(size_t i=0;i<inferred.num;++i)
            objects.push_back({cv::Rect2f(inferred.boxes[i].left,inferred.boxes[i].top,inferred.boxes[i].right-inferred.boxes[i].left,inferred.boxes[i].bottom-inferred.boxes[i].top),inferred.classes[i],inferred.scores[i]});
        tracked=tracker->update(objects);
        // 只保留本帧真正更新过的轨迹：离开画面的旧轨迹不能带着旧位置被反复写成新观测。
        // 下游融合会按自己的超时/漏检帧数决定是否继续沿用最后一次实测。
        const int current_frame_id=tracker->current_frame_id();
        tracked.erase(std::remove_if(tracked.begin(),tracked.end(),
            [current_frame_id](const STrack& track){return track.frame_id!=current_frame_id;}),tracked.end());
        if(armor_model&&tracked.size())
        {
            std::vector<cv::Mat> armors;
            std::vector<int> ids;
            armors.reserve(tracked.size()),ids.reserve(tracked.size());
            for(auto i=tracked.begin();i!=tracked.end();++i)
            {
                if(track_image.empty())
                    continue;
                float left=std::max(i->tlbr[0],0.0f),top=std::max(i->tlbr[1],0.0f),width=std::min(i->tlbr[2],static_cast<float>(track_image.cols))-left,height=std::min(i->tlbr[3],static_cast<float>(track_image.rows))-top; //tlbr=top, left, bottom and right edge
                if(width<1||height<1)
                    continue;
                armors.push_back(track_image(cv::Rect2f(left,top,width,height)).clone()); //Do not overflow; Make image continous
                ids.push_back(i->track_id);
            }
            track_labels=armor_infer(armors,ids,1000.0/delay.count());
        }
        return std::make_pair(tracked, track_labels);
    }
    trtyolo::DetectRes inferer::infer(const cv::Mat& img, int64_t timestamp_ms)
    {
        trtyolo::DetectRes inferred;
        result_ready_ = false;
        if(thread_pool.size()>0&&(timeout==std::chrono::milliseconds(0)&&thread_pool.size()==threads||thread_pool.front().wait_for(timeout)!=std::future_status::timeout)) //Get a inferred result if available
        {
            auto prediction = thread_pool.front().get();
            inferred = std::move(prediction.detections);
            predict_ms_ = prediction.predict_ms;
            thread_pool.pop_front();
            // 结果、输入图和采集时间必须同步出队；装甲板裁剪要用产生该车框的那一帧，
            // 不能用刚抓到的下一帧，否则车辆移动或推理积压时会裁到错误位置。
            if(!thread_images.empty())
            {
                track_image=std::move(thread_images.front());
                thread_images.pop_front();
            }
            if(!thread_timestamps_ms.empty())
            {
                result_timestamp_ms_=thread_timestamps_ms.front();
                thread_timestamps_ms.pop_front();
            }
            result_ready_ = true;
        }
        if(!img.empty())
        {
            //Detect
            if(thread_pool.size()<threads)
            {
                if(thread_pool.size()>=car_model_pool.size())
                    car_it=car_model_pool.insert(car_it,car_model->clone());
                const int64_t frame_timestamp_ms =
                    timestamp_ms > 0 ? timestamp_ms
                                     : std::chrono::duration_cast<std::chrono::milliseconds>(
                                           std::chrono::system_clock::now().time_since_epoch()).count();
                thread_images.push_back(img);           // 装甲板裁剪和后续坐标均使用原图
                thread_timestamps_ms.push_back(frame_timestamp_ms);
                cv::Mat inference_image = img;
                int pad_x = 0;
                int pad_y = 0;
                if (car_image_scale_ < 1.0f) {
                    const int resized_width = std::max(1, static_cast<int>(std::lround(img.cols * car_image_scale_)));
                    const int resized_height = std::max(1, static_cast<int>(std::lround(img.rows * car_image_scale_)));
                    cv::Mat resized;
                    cv::resize(img, resized, cv::Size(resized_width, resized_height), 0, 0, cv::INTER_AREA);
                    pad_x = (img.cols - resized_width) / 2;
                    pad_y = (img.rows - resized_height) / 2;
                    // 与 trtyolo 自身 letterbox 的默认填充值保持一致。
                    inference_image = cv::Mat(img.size(), img.type(), cv::Scalar::all(114));
                    resized.copyTo(inference_image(cv::Rect(pad_x, pad_y, resized_width, resized_height)));
                }
                const float scale_x = static_cast<float>(std::max(1, static_cast<int>(std::lround(img.cols * car_image_scale_)))) / img.cols;
                const float scale_y = static_cast<float>(std::max(1, static_cast<int>(std::lround(img.rows * car_image_scale_)))) / img.rows;
                thread_pool.push_back(std::async([pad_x, pad_y, scale_x, scale_y, original_width = img.cols, original_height = img.rows](cv::Mat input, trtyolo::DetectModel& model)->Prediction {
                    const auto started = std::chrono::steady_clock::now();
                    auto result = model.predict(trtyolo::Image(input.data, input.cols, input.rows));
                    const double predict_ms = std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - started).count();
                    if (scale_x < 1.0f || scale_y < 1.0f) {
                        for (auto& box : result.boxes) {
                            box.left = std::clamp((box.left - pad_x) / scale_x, 0.0f, static_cast<float>(original_width));
                            box.right = std::clamp((box.right - pad_x) / scale_x, 0.0f, static_cast<float>(original_width));
                            box.top = std::clamp((box.top - pad_y) / scale_y, 0.0f, static_cast<float>(original_height));
                            box.bottom = std::clamp((box.bottom - pad_y) / scale_y, 0.0f, static_cast<float>(original_height));
                        }
                        for (size_t i = result.boxes.size(); i-- > 0; ) {
                            const auto& box = result.boxes[i];
                            if (box.right <= box.left || box.bottom <= box.top) {
                                result.boxes.erase(result.boxes.begin() + i);
                                if (i < result.classes.size()) result.classes.erase(result.classes.begin() + i);
                                if (i < result.scores.size()) result.scores.erase(result.scores.begin() + i);
                            }
                        }
                        result.num = static_cast<int>(result.boxes.size());
                    }
                    return {std::move(result), predict_ms};
                }, inference_image, std::ref(**car_it)));
                ++car_it;
                if(car_it==car_model_pool.end())
                    car_it=car_model_pool.begin();
            }
            else
                ++dropped_;
        }
        return inferred;
    }
}
