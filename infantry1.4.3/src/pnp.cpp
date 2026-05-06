#include "pnp.hpp"
#include <cmath>
#include <iostream>

using namespace cv;
using namespace std;

// 大装甲板尺寸（单位：米）
// 宽135mm 高125mm

/*（流程）
摄像头画面
   ↓
识别装甲板四点
   ↓
solvePnP()
   ↓
得到目标三维坐标 tvec(x,y,z)
   ↓
计算 yaw / pitch / distance
   ↓
发给云台
*/
   
PnPSolver::PnPSolver(const cv::FileStorage& fs)
{
    // 相机内参（你后期替换成自己标定值）
    // fx fy cx cy
    double fx = (double)fs["camera_matrix"]["fx"];//水平焦距
    double fy = (double)fs["camera_matrix"]["fy"];//垂直焦距
    double cx = (double)fs["camera_matrix"]["cx"];//中心x
    double cy = (double)fs["camera_matrix"]["cy"];//中心y

    //相机模型k(像素坐标转空间射线)
    camera_matrix_ = (Mat_<double>(3,3) <<
        fx, 0,  cx,
        0,  fy, cy,
        0,  0,  1
    );

    // 畸变系数(矫正镜头)，k是径向，p是切向
    double k1 = (double)fs["dist_coeffs"]["k1"];//主畸
    double k2 = (double)fs["dist_coeffs"]["k2"];//二阶
    double p1 = (double)fs["dist_coeffs"]["p1"];//水平
    double p2 = (double)fs["dist_coeffs"]["p2"];//垂直
    double k3 = (double)fs["dist_coeffs"]["k3"];//高阶

    dist_coeffs_ = (Mat_<double>(5,1) <<
        k1, k2, p1, p2, k3
    );
    //装甲板尺寸
    double armor_width  = (double)fs["pnp"]["armor_width"];
    double armor_height = (double)fs["pnp"]["armor_height"];
   
    object_points_.clear();
    // 顺序：左上 右上 右下 左下
    object_points_.push_back(Point3f(-armor_width/2, -armor_height/2, 0));
    object_points_.push_back(Point3f( armor_width/2, -armor_height/2, 0));
    object_points_.push_back(Point3f( armor_width/2,  armor_height/2, 0));
    object_points_.push_back(Point3f(-armor_width/2,  armor_height/2, 0));
}

bool PnPSolver::solve(const std::vector<cv::Point2f>& image_points,
                      cv::Mat& rvec,
                      cv::Mat& tvec)
{
    if(image_points.size() != 4)
        return false;

    bool success = cv::solvePnP(
        object_points_, //真实四点
        image_points, //图像四点
        camera_matrix_, 
        dist_coeffs_,
        rvec, //旋转向量（方向）
        tvec, //平移向量（位置）
        false,
        cv::SOLVEPNP_IPPE
    );

    return success;
}
//输出yaw,pitch,distance
bool PnPSolver::solveAngle(const std::vector<cv::Point2f>& image_points,
                           double& yaw,
                           double& pitch,
                           double& distance)
{
    cv::Mat rvec, tvec;

    if(!solve(image_points, rvec, tvec))
        return false;

    double x = tvec.at<double>(0);//x 右
    double y = tvec.at<double>(1);//y 下
    double z = tvec.at<double>(2);//z 前

    // 计算距离
    distance = std::sqrt(x*x + y*y + z*z);

    // 角度（弧度转角度）
    yaw   = std::atan2(x, z) * 180.0 / CV_PI;//x 小左大右
    pitch = atan2(-y, z) * 180.0 / CV_PI;//云台图像正负相反
    
    yaw +=6.8;//右+左—（相机枪管不同轴）
    pitch += 7.7;//重力补偿（1.5度)+上—下
    
    std::cout << "Yaw=" << yaw //打印数据，方便后面调试
              << " Pitch=" << pitch
              << " Dist=" << distance
              << std::endl;
    return true;       
}
//输出是原始值，未结合卡尔曼
//重力补偿是固定值
//未做预测，可能打偏