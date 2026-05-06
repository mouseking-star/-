#pragma once
#include <opencv2/opencv.hpp>
#include <vector>
#include <string>

// ==============================
// 矩形灯条结构体
// ==============================
struct LightBar {
    cv::RotatedRect rrect;
    cv::Point2f center;
    float length;
    float width;
    float angle;
    bool valid;
};

// ==============================
// 装甲板结构体
// ==============================
struct Armor {
    std::vector<LightBar> bars;
    cv::Point2f center;
    cv::Point2f kf_center;
    cv::Rect rect;

    std::vector<cv::Point2f> corners;   // ← 新增这个
    
    bool valid;
};

// ==============================
// 扩展卡尔曼滤波器 (EKF)
// ==============================

class KalmanTracker {
public:
    KalmanTracker(double fx, double fy, double cx, double cy);
    void init(cv::Point2f measure);
    void reset();
    void loseTarget();
    void checkStatic(cv::Point2f current_pred); // 声明函数
    cv::Point2f update(cv::Point2f measure);
    cv::Point3f get3DPosition();
    float MAX_DIST_PIXEL = 100.0f;

private:
    cv::KalmanFilter kf;
    double fx, fy, cx, cy;
    double dt;
    bool is_init;
    int lose_count;
    int max_lost;
    int static_count;             // 停滞计数
    int frame_count; 
    cv::Point2f last_static_point;// 上一帧点
};

// ==============================
// BBJC 检测器
// ==============================
class BBJC {
private:
    bool use_otsu;
    int binary_thresh;
    int kernel_w, kernel_h;
    int open_iter, close_iter;

    KalmanTracker tracker;
    std::vector<cv::Point2f> kalman_trajectory;
    const int max_trajectory_length = 10;

    cv::Mat colorThreshold(const cv::Mat& frame);
    std::vector<LightBar> findLightBars(cv::Mat& bin);
    Armor matchBarsToArmor(std::vector<LightBar>& bars);
    std::vector<Armor> findArmors(cv::Mat& mask);

public:
    //   BBJC(const std::string& config_path, double fx, double fy, double cx, double cy);
    BBJC(const cv::FileStorage& fs, double fx, double fy, double cx, double cy);
    ~BBJC();
    
    std::vector<Armor> detect(const cv::Mat& frame);
    void drawResults(cv::Mat& frame, const std::vector<Armor>& armors);
    void resetTracker() { tracker.reset(); }
};
