// 来源：radar_station/src/inferer.cpp，本工程按 T-DT 目录风格重组，保留海康相机采集与检测主流程。
#include "inferer.hpp"
#include "common.hpp"
#include "convert.h"
#include <iostream>
#include <tuple>
#include <utility>
#include <chrono>
#include <future>
#include <vector>
#include <algorithm>
#include <deque>
#include <map>
#include <filesystem>
#include "opencv2/core.hpp"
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
    inferer::inferer(const char* car_engine, bool car_BGR, const std::tuple<int,int,float>& image_arg, const char* armor_engine, bool armor_BGR)
    {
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
    std::map<int, std::pair<uint8_t,float>> inferer::armor_infer(const std::vector<cv::Mat>& cars, const std::vector<int>& ids, float fps)
    {
        std::map<int,std::pair<uint8_t,float>> tracking=track_labels;
        std::vector<trtyolo::DetectRes> inferred;
        inferred.reserve(cars.size());
        for(auto it=cars.begin();it<cars.end();it+=armor_model->batch())
        {
            std::vector<trtyolo::Image> imgs; //For inference
            auto end=std::min(it+armor_model->batch(),cars.end());
            imgs.reserve(end-it);
            for(auto i=it;i!=end;++i)
                imgs.emplace_back(i->data,i->cols,i->rows); //Convert to yolo-trt format
            std::vector<trtyolo::DetectRes>&& tmp=armor_model->predict(imgs);
            std::move(tmp.begin(),tmp.end(),std::back_inserter(inferred));
        }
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
            inferred=thread_pool.front().get();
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
                thread_images.push_back(img);           // Mat 浅拷贝，数据由引用计数保持
                thread_timestamps_ms.push_back(frame_timestamp_ms);
                thread_pool.push_back(std::async([](cv::Mat img, trtyolo::DetectModel& car_model)->trtyolo::DetectRes{return car_model.predict(trtyolo::Image(img.data,img.cols,img.rows));},img,std::ref(**car_it)));
                ++car_it;
                if(car_it==car_model_pool.end())
                    car_it=car_model_pool.begin();
            }
            else
                std::cerr<<"Warning: Dropped a new frame due to full thread pool"<<std::endl;
        }
        std::cerr<<"Threads (Using/Pool/Max): "<<thread_pool.size()<<'/'<<car_model_pool.size()<<'/'<<threads<<std::endl;
        return inferred;
    }
}
