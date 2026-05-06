#include "armor_detector.hpp"
#include <iostream>
#include <cmath>
#include <algorithm>
#include <vector>

using namespace cv;
using namespace std;

KalmanTracker::KalmanTracker(double _fx, double _fy, double _cx, double _cy)
    : fx(_fx), fy(_fy), cx(_cx), cy(_cy), dt(1.0),//时间间隔（假设每帧间隔1秒）
      is_init(false), lose_count(0), static_count(0),
      last_static_point(0,0), frame_count(0) {  // 帧计数器初始化

    const int state_dim = 6;// [X, Y, Z, Vx, Vy, Vz]
    const int meas_dim = 2;// [u, v]
    const int control_dim = 0;// 无控制输入

    kf.init(state_dim, meas_dim, control_dim, CV_32F);//
    //kf.init(状态维度, 测量维度, 控制维度, 数据类型);

    kf.transitionMatrix = (Mat_<float>(6, 6) <<
        1, 0, 0, dt, 0, 0,
        0, 1, 0, 0, dt, 0,
        0, 0, 1, 0, 0, dt,
        0, 0, 0, 1, 0, 0,
        0, 0, 0, 0, 1, 0,
        0, 0, 0, 0, 0, 1
    );
    //状态转移矩阵，描述了状态如何随时间变化。这里假设位置由速度线性变化。
    setIdentity(kf.processNoiseCov, Scalar::all(1e-2));//过程噪声协方差矩阵，表示模型的不确定性。较小的值表示对模型的信任较高。
    kf.processNoiseCov.at<float>(3, 3) = 2e-2;//X轴的相信度
    kf.processNoiseCov.at<float>(4, 4) = 6e-2;//Y轴的相信度
    kf.processNoiseCov.at<float>(5, 5) = 5e-2;//Z轴的相信度

    setIdentity(kf.measurementNoiseCov, Scalar::all(1.0));//相信相机测量的程度，较大的值表示对测量的信任较低。
    setIdentity(kf.errorCovPost, Scalar::all(1.0));//后验错误协方差矩阵，表示对当前状态估计的信任程度。较小的值表示对当前估计的信任较高。
}

void KalmanTracker::init(Point2f measure) {
    double init_Z = 1000.0;
    double init_X = (measure.x - cx) * init_Z / fx;
    double init_Y = (measure.y - cy) * init_Z / fy;

    /*
    像素坐标 (u, v)

    正投影公式（3D → 2D）
        u = fx * X / Z + cx
        v = fy * Y / Z + cy
    反投影公式（2D → 3D，假设初始深度 Z 已知）
        X = (u - cx) * Z / fx
        Y = (v - cy) * Z / fy
    */


    kf.statePost = (Mat_<float>(6, 1) << init_X, init_Y, init_Z, 0.0, 0.0, 0.0);
    is_init = true;
    lose_count = 0;
    static_count = 0;
    frame_count = 0;          // 初始化帧计数
    last_static_point = measure;

    /*
    接收 第一帧检测到的 2D 像素坐标。
    假设 一个深度值，利用相机内参算出 3D 坐标。
    启动 卡尔曼滤波器，将位置和初始速度（0）填入状态向量。
    重置 所有逻辑计数器，开始正式跟踪。  
    */
}

void KalmanTracker::reset() {
    is_init = false;
    lose_count = 0;
    static_count = 0;
    frame_count = 0;          // 重置时清空帧数
}

void KalmanTracker::loseTarget() {
    if (!is_init) return;

    lose_count++;
    if (lose_count > 5) {
        reset();
        cout << "目标丢失，已重置卡尔曼" << endl;
    }
}

void KalmanTracker::checkStatic(Point2f current_pred) {
    if (!is_init) return;

    double dist = norm(current_pred - last_static_point);
    const float static_threshold = 2.0f;
    const int static_frames = 20;

    if (dist < static_threshold) {
        static_count++;
    } else {
        static_count = 0;
    }

    if (static_count > static_frames) {
        reset();
        cout << "预测点长期停滞，已重启卡尔曼" << endl;
    }

    last_static_point = current_pred;
}

Point2f KalmanTracker::update(Point2f measure) {
    if (!is_init) {
        init(measure);
        return measure;
    }

    // ==============================
    // ✅ 每 100 帧强制重启
    // ==============================
    frame_count++;
    const int FORCE_RESET_FRAMES = 100;
    if (frame_count >= FORCE_RESET_FRAMES) {
        reset();
        cout << "✅ 每100帧强制重启卡尔曼" << endl;
        return measure;
    }

    lose_count = 0;

    Mat pred_state = kf.predict();
    //状态预测，得到预测的状态向量。这个向量包含了预测的3D位置和速度。现实（米）
    float Xp = pred_state.at<float>(0);// 预测的 X 坐标
    float Yp = pred_state.at<float>(1);// 预测的 Y 坐标
    float Zp = pred_state.at<float>(2);// 预测的 Z 坐标
    if (Zp < 100.0) Zp = 100.0;

    float u_pred = fx * Xp / Zp + cx;
    float v_pred = fy * Yp / Zp + cy;
    Point2f pred_point(u_pred, v_pred);

    checkStatic(pred_point);// 检查预测点是否停滞


    //；测量更新，计算测量残差，并使用残差来校正卡尔曼滤波器的状态估计。最后返回更新后的预测点。模拟（像素）
    Mat h_pred = (Mat_<float>(2, 1) << u_pred, v_pred);

    Mat H = Mat::zeros(2, 6, CV_32F);
    H.at<float>(0, 0) = fx / Zp;
    H.at<float>(0, 2) = -fx * Xp / (Zp * Zp);
    H.at<float>(1, 1) = fy / Zp;
    H.at<float>(1, 2) = -fy * Yp / (Zp * Zp);
    kf.measurementMatrix = H;
    //H是测量矩阵，描述了如何从状态空间映射到测量空间。这里我们只测量位置，所以只有前3列有值。
    //也就是说，测量值（像素坐标）是状态向量（3D位置和速度）的线性组合，权重由相机内参和预测的深度决定。


    Mat z_meas = (Mat_<float>(2, 1) << measure.x, measure.y);//将u，v的像素坐标转换为测量向量，准备进行卡尔曼滤波器的校正步骤。
    Mat residual = z_meas - h_pred;//计算测量残差，即实际测量值与预测测量值之间的差异。这表示了当前测量与预测之间的误差。
    kf.correct(residual);//使用残差更新卡尔曼滤波器，调整状态估计。

    float X_up = kf.statePost.at<float>(0);// 更新后的 X 坐标
    float Y_up = kf.statePost.at<float>(1);// 更新后的 Y 坐标
    float Z_up = kf.statePost.at<float>(2);// 更新后的 Z 坐标
    if (Z_up < 100.0) Z_up = 100.0;// 防止深度过小导致投影不稳定

    float final_u = fx * X_up / Z_up + cx;
    float final_v = fy * Y_up / Z_up + cy;
    return Point2f(final_u, final_v);// 返回更新后的预测点
}

Point3f KalmanTracker::get3DPosition() {
    if (!is_init) return Point3f(0, 0, 0);
    return Point3f(
        kf.statePost.at<float>(0),
        kf.statePost.at<float>(1),
        kf.statePost.at<float>(2)
    );
}

// ==============================
// 【BBJC 构造函数】
// ==============================

// 修改构造函数
// BBJC 构造函数（从 YAML 读取）
BBJC::BBJC(const FileStorage& fs, double fx, double fy, double cx, double cy)
    : tracker(fx, fy, cx, cy) 
{
    // 读取参数
    use_otsu         = (int)fs["detector"]["use_otsu"];
    binary_thresh    = (float)fs["detector"]["binary_thresh"];
    kernel_w         = (int)fs["detector"]["kernel_w"];
    kernel_h         = (int)fs["detector"]["kernel_h"];
    open_iter        = (int)fs["detector"]["open_iter"];
    close_iter       = (int)fs["detector"]["close_iter"];

    // 安全检查
    if (kernel_w <= 0) kernel_w = 3;
    if (kernel_h <= 0) kernel_h = 3;
    if (kernel_w % 2 == 0) kernel_w += 1;
    if (kernel_h % 2 == 0) kernel_h += 1;
    if (open_iter <= 0) open_iter = 2;
    if (close_iter <= 0) close_iter = 2;

    cout << "BBJC initialized from YAML config" << endl;
}


BBJC::~BBJC() = default;

// ==============================
// 【BBJC 颜色阈值分割】
// ==============================
Mat BBJC::colorThreshold(const Mat& frame) {
    Mat gray, dark, mask;

    // ==========================================
    // 【修复】智能判断通道数
    // ==========================================
    if (frame.channels() == 3) {
        // 如果是彩色图，才进行转换
        cvtColor(frame, gray, COLOR_BGR2GRAY);
    } else {
        // 如果已经是灰度图，直接使用
        gray = frame;
    }

    // 下面的代码保持不变
    gray.convertTo(dark, CV_8U, 0.35, -70.0);

    threshold(dark, mask, 0, 255, THRESH_BINARY | THRESH_OTSU);

    Mat kernel_open = getStructuringElement(MORPH_RECT, Size(2, 2));
    morphologyEx(mask, mask, MORPH_OPEN, kernel_open, Point(-1, -1), open_iter);

    Mat kernel_close = getStructuringElement(MORPH_RECT, Size(3, 3));
    morphologyEx(mask, mask, MORPH_CLOSE, kernel_close, Point(-1, -1), close_iter);

    Mat kernel_erode = getStructuringElement(MORPH_RECT, Size(3, 1));
    erode(mask, mask, kernel_erode);

    imshow("Mask", mask);
    return mask;
}

// ==============================
// 【BBJC 寻找矩形灯条】
// ==============================
vector<LightBar> BBJC::findLightBars(Mat& bin) {
    vector<LightBar> res;
    vector<vector<Point>> contours;
    
    findContours(bin, contours, RETR_EXTERNAL, CHAIN_APPROX_SIMPLE);

    for (auto& cnt : contours) {
        float cnt_area = contourArea(cnt);
        if (cnt_area < 60 || cnt_area > 1500) continue;
        if (cnt.size() < 4) continue;

        RotatedRect rrect = minAreaRect(cnt);
        float w = rrect.size.width;
        float h = rrect.size.height;
        float length = max(w, h);
        float width = min(w, h);
        float ratio = length / width;

        if (ratio < 2.0 || ratio > 10.0) continue;
        if (length < 15 || width < 3) continue;

        float final_angle = rrect.angle;
        if (w > h) final_angle -= 90.0f;

        if (fabs(final_angle) > 30.0f) {
            continue;
        }

        LightBar bar;
        bar.rrect = rrect;
        bar.center = rrect.center;
        bar.length = length;
        bar.width = width;
        bar.angle = final_angle;
        bar.valid = true;
        res.push_back(bar);
    }
    return res;
}

// ==============================
// 【BBJC 匹配灯条成装甲板】
// ==============================
Armor BBJC::matchBarsToArmor(vector<LightBar>& bars) {
    Armor armor;
    if (bars.size() < 2) return armor;

    float best_score = -1.0f;
    int a = -1, b = -1;

    for (int i = 0; i < bars.size(); i++) {
        for (int j = i + 1; j < bars.size(); j++) {
            auto& b1 = bars[i];
            auto& b2 = bars[j];

            float y_diff = abs(b1.center.y - b2.center.y);
            if (y_diff > 50) continue;

            float len_ratio = max(b1.length, b2.length) / min(b1.length, b2.length);
            if (len_ratio > 2.0) continue;

            float angle_diff = abs(b1.angle - b2.angle);
            if (angle_diff > 30 && angle_diff < 150) continue;

            float dist = norm(b1.center - b2.center);
            float avg_len = (b1.length + b2.length) / 2.0f;
            if (dist < avg_len * 0.5 || dist > avg_len * 4.0) continue;

            float score = 1.0f / (1.0f + y_diff + len_ratio * 10 + angle_diff);
            if (score > best_score) {
                best_score = score;
                a = i;
                b = j;
            }
        }
    }

    if (a < 0) return armor;

    auto left = bars[a];
    auto right = bars[b];

    if (left.center.x > right.center.x)
     swap(left, right);

    armor.bars.push_back(left);
    armor.bars.push_back(right);
    armor.center = (left.center + right.center) * 0.5f;
    armor.kf_center = tracker.update(armor.center);
    armor.rect = Rect(
    min(left.center.x, right.center.x) - 10,
    min(left.center.y, right.center.y) - 10,
    abs(left.center.x - right.center.x) + 20,
    abs(left.center.y - right.center.y) + 20
);
   //armor.valid = true;
// ===============================
// 关键修复：生成四角点 corners
// 顺序：左上 右上 右下 左下
// ===============================

    Point2f lpts[4], rpts[4];
    left.rrect.points(lpts);
    right.rrect.points(rpts);

    vector<Point2f> lp(lpts, lpts + 4);
    vector<Point2f> rp(rpts, rpts + 4);

    sort(lp.begin(), lp.end(),
        [](Point2f a, Point2f b){ return a.y < b.y; });

    sort(rp.begin(), rp.end(),
        [](Point2f a, Point2f b){ return a.y < b.y; });

    Point2f left_top    = (lp[0].x < lp[1].x) ? lp[0] : lp[1];
    Point2f left_bottom = (lp[2].x < lp[3].x) ? lp[2] : lp[3];

    Point2f right_top    = (rp[0].x > rp[1].x) ? rp[0] : rp[1];
    Point2f right_bottom = (rp[2].x > rp[3].x) ? rp[2] : rp[3];

    armor.corners = {
    left_top,
    right_top,
    right_bottom,
    left_bottom
};

    armor.valid = true;
    return armor;
}

// ==============================
// 【BBJC 寻找装甲板】
// ==============================
vector<Armor> BBJC::findArmors(Mat& mask) {
    vector<Armor> armors;
    auto bars = findLightBars(mask);
    Armor armor = matchBarsToArmor(bars);
    if (armor.valid) {
        armors.push_back(armor);
    }
    return armors;
}

// ==============================
// 【BBJC 主检测函数】
// ==============================
vector<Armor> BBJC::detect(const Mat& frame) {
    Mat mask = colorThreshold(frame);
    return findArmors(mask);
}

// ==============================
// 【BBJC 可视化函数】
// ==============================

void BBJC::drawResults(Mat& frame, const vector<Armor>& armors) {
    for (auto& armor : armors) {
    /*    // 画矩形灯条（红色）
        for (auto& bar : armor.bars) {
            if (bar.valid) {
                Point2f pts[4];
                bar.rrect.points(pts);
                for (int i = 0; i < 4; i++) {
                    line(frame, pts[i], pts[(i+1)%4], Scalar(0, 0, 255), 2);
                }
                circle(frame, bar.center, 3, Scalar(0, 255, 255), -1);
            }
        }
    */
        // 画装甲板框（绿色）
        if (armor.valid) {
            rectangle(frame, armor.rect, Scalar(0, 255, 0), 2);
            
            // 画卡尔曼滤波中心（蓝色瞄准框）
            Point c = armor.kf_center;
            int box_size = 20;
            Rect aim_box(c.x - box_size/2, c.y - box_size/2, box_size, box_size);
            rectangle(frame, aim_box, Scalar(255, 220, 0), 2);
            line(frame, Point(c.x - box_size/2 - 5, c.y), Point(c.x + box_size/2 + 5, c.y), Scalar(255, 0, 0), 1);
            line(frame, Point(c.x, c.y - box_size/2 - 5), Point(c.x, c.y + box_size/2 + 5), Scalar(255, 0, 0), 1);
            circle(frame, c, 3, Scalar(255, 220, 0), -1);
        }
    }
}
