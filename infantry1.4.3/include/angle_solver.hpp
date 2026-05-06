#pragma once
#include <opencv2/opencv.hpp>
using namespace cv;
using namespace std;

class AngleSolver {
private:
    Mat camera_matrix;
    Mat dist_coeffs;
    Mat map1, map2;
    bool map_inited;
    double fx, fy, cx, cy;

public:
    // 从 YAML 读取参数
    AngleSolver(const FileStorage& fs); 
    void undistort(Mat& src, Mat& dst);
    void calculateAngle(Point2f p, float& yaw, float& pitch);
};
