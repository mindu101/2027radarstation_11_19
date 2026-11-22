// 来源：修改v2.0.md 第五节第 2 项；验证 ByteTrack 空帧缓冲期和低置信度更新行为。
#include <iostream>
#include <vector>

#include "BYTETracker.h"

namespace {

Object detection(float x, float y, float width, float height, float score) {
    Object object;
    object.rect = cv::Rect_<float>(x, y, width, height);
    object.label = 0;
    object.prob = score;
    return object;
}

}  // namespace

int main() {
    // A. 超过缓冲期后重新出现，不应复用旧轨迹号。
    {
        BYTETracker tracker(30, 10, false);  // max_time_lost = 10 帧
        int first_id = -1;
        for (int frame = 0; frame < 3; ++frame) {
            const auto output = tracker.update({detection(100, 100, 50, 100, .9f)});
            if (!output.empty()) first_id = output.back().track_id;
        }
        if (first_id < 0) {
            std::cerr << "FAIL: no track created" << std::endl;
            return 1;
        }
        for (int frame = 0; frame < 20; ++frame) tracker.update({});
        // 新轨迹在非首帧先成为 unconfirmed，连续两帧命中后才转正。
        tracker.update({detection(100, 100, 50, 100, .9f)});
        const auto output = tracker.update({detection(100, 100, 50, 100, .9f)});
        if (output.empty()) {
            std::cerr << "FAIL: no track after empty buffer" << std::endl;
            return 2;
        }
        if (output.back().track_id == first_id) {
            std::cerr << "FAIL: old track id reused after buffer expiry" << std::endl;
            return 3;
        }
    }

    // B. 单个低置信度观测应更新已有轨迹，而不是提前返回空结果。
    {
        BYTETracker tracker(30, 30, false);
        int track_id = -1;
        for (int frame = 0; frame < 3; ++frame) {
            const auto output = tracker.update({detection(100, 100, 50, 100, .9f)});
            if (!output.empty()) track_id = output.back().track_id;
        }
        if (track_id < 0) {
            std::cerr << "FAIL: no track before low-confidence frame" << std::endl;
            return 4;
        }
        const auto output = tracker.update({detection(100, 100, 50, 100, .3f)});
        if (output.empty()) {
            std::cerr << "FAIL: low-confidence observation dropped existing track" << std::endl;
            return 5;
        }
        if (output.back().track_id != track_id) {
            std::cerr << "FAIL: low-confidence observation changed track id" << std::endl;
            return 6;
        }
        // 空帧必须仍然安全（防崩溃回归）。
        for (int frame = 0; frame < 5; ++frame) tracker.update({});
    }

    std::cout << "PASS: bytetrack empty-buffer and low-confidence regression" << std::endl;
    return 0;
}
