#ifndef PNP_HPP
#define PNP_HPP

#include <opencv2/opencv.hpp>
#include <vector>

class PnPSolver
{
public:
    // 构造函数（读取yaml）
    PnPSolver(const cv::FileStorage& fs);

    // 输入四个角点，输出位置与角度
    bool solve(const std::vector<cv::Point2f>& image_points,
               cv::Mat& rvec,
               cv::Mat& tvec);
               
    // 直接输出 yaw pitch（角度制）
    bool solveAngle(const std::vector<cv::Point2f>& image_points,
                    double& yaw,
                    double& pitch,
                    double& distance);

private:
    std::vector<cv::Point3f> object_points_;
    cv::Mat camera_matrix_;
    cv::Mat dist_coeffs_;

};

#endif