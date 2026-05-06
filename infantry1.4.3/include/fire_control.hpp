#pragma once
#include <chrono>
#include <opencv2/opencv.hpp> 

class FireController
{
public:
    FireController(const cv::FileStorage& fs);


    // 手动控制
    void start();   // 开始发射
    void stop();    // 停止发射

    // 更新（每帧调用）
    void update(bool has_target);

    // 是否发射
    bool shouldShoot() const;

private:
    bool manual_on_;      // 手动开关
    bool shooting_;       // 当前是否发射

    int lost_count_;      // 丢目标计数
    int lost_threshold_;  // 自动停止阈值（帧数）

};