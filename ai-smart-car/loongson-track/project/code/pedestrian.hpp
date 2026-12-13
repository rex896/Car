#pragma once

#include <atomic>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <opencv2/core.hpp>
#include "car_config.h"

// 行人判断独立于循迹和斑马线。单个推理线程只取最新帧。
class Pedestrian
{
public:
    Pedestrian();
    ~Pedestrian();
    void submit(const cv::Mat& frame);
    bool waiting() const { return waiting_.load(); }
    float probability() const { return probability_.load(); }

private:
    void run();
    std::atomic<float> probability_{-1.0f};
    std::atomic<bool> waiting_{CAR_PERSON_ENABLE != 0};
    std::mutex mutex_;
    std::condition_variable ready_;
    cv::Mat pending_;
    bool fresh_ = false;
    bool stopping_ = false;
    std::thread worker_;
};
