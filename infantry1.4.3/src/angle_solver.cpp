#include "angle_solver.hpp"

// 从 YAML 加载内参和畸变系数
AngleSolver::AngleSolver(const FileStorage& fs) {
    map_inited = false;

    // 读取内参
    double fx = fs["camera_matrix"]["fx"];//x轴焦距
    double fy = fs["camera_matrix"]["fy"];//y轴焦距
    double cx = fs["camera_matrix"]["cx"];//主点x坐标
    double cy = fs["camera_matrix"]["cy"];//主点y坐标



    camera_matrix = (Mat_<double>(3,3) <<
        fx, 0, cx,
        0, fy, cy,
        0, 0, 1
    );
    //把相机拍摄的 3D 世界坐标，转换成图像上的 2D 像素坐标
    //知道 3D 点位置→计算它在照片上的像素位置


    // 读取畸变系数
    double k1 = fs["dist_coeffs"]["k1"];//径向畸变系数1
    double k2 = fs["dist_coeffs"]["k2"];//径向畸变系数2
    double p1 = fs["dist_coeffs"]["p1"];//切向畸变系数1
    double p2 = fs["dist_coeffs"]["p2"];//切向畸变系数2
    double k3 = fs["dist_coeffs"]["k3"];//径向畸变系数3


    dist_coeffs = (Mat_<double>(1,5) << k1, k2, p1, p2, k3);

    this->fx = fx;
    this->fy = fy;
    this->cx = cx;
    this->cy = cy;
}

void AngleSolver::undistort(Mat& src, Mat& dst) {
    if (!map_inited) {
        Size s = src.size();
        Mat newCam = getOptimalNewCameraMatrix(camera_matrix, dist_coeffs, s, 1, s);
        initUndistortRectifyMap(camera_matrix, dist_coeffs, Mat(), newCam, s, CV_16SC2, map1, map2);
        map_inited = true;
    }
    remap(src, dst, map1, map2, INTER_LINEAR);
}

void AngleSolver::calculateAngle(Point2f p, float& yaw, float& pitch) {
    yaw = atan2(p.x - cx, fx) * 180.0 / CV_PI;
    pitch = atan2(p.y - cy, fy) * 180.0 / CV_PI;
}
