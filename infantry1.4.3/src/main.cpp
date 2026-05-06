#include <opencv2/opencv.hpp>
#include <iostream>
#include <cmath>
#include <sstream>
#include <iomanip>

#include "mvs_camera.hpp"
#include "angle_solver.hpp"
#include "armor_detector.hpp"
#include "pnp.hpp"
#include "sk.hpp"
#include "utils.hpp"
#include "fire_control.hpp"

using namespace cv;
using namespace std;

int main() {
    cout << "Program start OK" << endl;

    // ================= 加载 YAML 配置 =================
    FileStorage fs("config.yaml", FileStorage::READ);
    if (!fs.isOpened()) {
        logError("Cannot open config.yaml");
        return -1;
    }

    // ================= 初始化模块 =================
    // 1. 角度解算（从YAML）
    AngleSolver solver(fs);//读取相机参数

    // 2. 相机内参
    double fx = fs["camera_matrix"]["fx"];
    double fy = fs["camera_matrix"]["fy"];
    double cx = fs["camera_matrix"]["cx"];
    double cy = fs["camera_matrix"]["cy"];

    // 3. 装甲检测器（从YAML）
    BBJC detector(fs, fx, fy, cx, cy);

    // 4. PnP 解算
    PnPSolver pnp(fs);

    // 5. 串口
    string serial_port = fs["serial"]["port"];
    int baudrate = fs["serial"]["baudrate"];

    SerialPort sp;
    if (!sp.openPort(serial_port, baudrate)) {
        logError("Serial open failed");
        return -1;
    }

    // 6. 发射控制
    FireController fire_ctrl(fs);

    // 7. PID 参数（控制云台速度）
    float Kp = fs["control"]["Kp"];
    float max_out = fs["control"]["max_out"];
    float dead_zone = fs["control"]["dead_zone"];

    // 8. 相机参数
    int cam_w = fs["camera"]["width"];
    int cam_h = fs["camera"]["height"];
    double expo = fs["camera"]["exposure"];
    double gain = fs["camera"]["gain"];

    // 9. 打开相机
    MvsCamera cam;
    if (!cam.open(cam_w, cam_h, expo, gain))
    {
        logError("Camera open failed");
        return -1;
    }

    cout << "Camera open success." << endl;

    // ================= 主循环 =================
    Mat frame, undistorted_frame;// 原图|拉直后的图
    Mat display_frame;
    RecvData recv{};//接收数据结构体,初始化
    SendData send{};//发送给下位机数据包
    
    struct SendData
    {
        float servo1_pitch = 0.0f;
        float servo2_pitch = 0.0f;
        float servo3_yaw   = 0.0f;
        uint8_t shoot      = 0;
    };


    float current_pitch = 0.0f;
    float current_yaw   = 0.0f;

    // 用于显示的PNP结果
    double display_yaw = 0.0;
    double display_pitch = 0.0;
    double display_distance = 0.0;

    while (true) {
        if (!cam.getFrame(frame) || frame.empty()) {
            logError("Get frame failed");
            continue;
        }

        // 串口接收
        //sp.receiveData(recv);
        bool serial_ok = sp.receiveData(recv);
        // 去畸变
        solver.undistort(frame, undistorted_frame);

        // 检测
        vector<Armor> armors = detector.detect(undistorted_frame);
        bool has_target = !armors.empty();//是否发现目标
        
        double target_yaw   = recv.current_yaw;
        double target_pitch = recv.current_pitch;
        double distance     = 0;

       // double target_yaw   = current_yaw;
       //double target_pitch = current_pitch;
       // double distance     = 0;

        // PnP解算(通过四个点)
        if (has_target)
        {
            bool ok = pnp.solveAngle(
                armors[0].corners,
                target_yaw,
                target_pitch,
                distance
            );

            if (ok)
            {
                display_yaw = target_yaw;
                display_pitch = target_pitch;
                display_distance = distance;
            }
            else
            {
                has_target = false;
            }
        }


        // 键盘控制发射
        int key = waitKey(1);
        if (key == 'q') fire_ctrl.start();
        if (key == 'e') fire_ctrl.stop();
        if (key == 27) break;

        // 更新发射逻辑
        fire_ctrl.update(has_target);

        // ================= 云台控制 =================
        if (has_target) {
            float p_err = target_pitch - recv.current_pitch;
            float y_err = target_yaw - recv.current_yaw;
//目标角度-当前角度
           // float p_err = target_pitch - current_pitch;
           // float y_err = target_yaw   - current_yaw;

            float p_out = Kp * p_err;
            float y_out = Kp * y_err;
//限幅
            if (p_out > max_out) p_out = max_out;
            if (p_out < -max_out) p_out = -max_out;

            if (y_out > max_out) y_out = max_out;
            if (y_out < -max_out) y_out = -max_out;
//死区防抖
            if (fabs(p_err) < dead_zone) p_out = 0;
            if (fabs(y_err) < dead_zone) y_out = 0;
//输出
            send.servo1_pitch = recv.current_pitch + p_out * 0.5f;
            send.servo2_pitch = recv.current_pitch + p_out * 0.5f;
            send.servo3_yaw   = recv.current_yaw + y_out;

           // send.servo1_pitch = current_pitch + p_out * 0.5f;
           // send.servo2_pitch = current_pitch + p_out * 0.5f;
           // send.servo3_yaw   = current_yaw + y_out;
        } else {
            send.servo1_pitch = recv.current_pitch;
            send.servo2_pitch = recv.current_pitch;
            send.servo3_yaw   = recv.current_yaw;
//无目标保持当前位置
           // send.servo1_pitch = current_pitch;
           // send.servo2_pitch = current_pitch;
           // send.servo3_yaw   = current_yaw;
        }

        // 发射信号
        send.shoot = fire_ctrl.shouldShoot() ? 1 : 0;

        // 发送数据
        sp.sendData(send);

        // ============ 调试输出 ============
        // 显示
        detector.drawResults(undistorted_frame, armors);

        if (undistorted_frame.channels() == 1) {
            cvtColor(undistorted_frame, display_frame, COLOR_GRAY2BGR);
        } else {
            display_frame = undistorted_frame;
        }

        // 显示PNP结果
        if (has_target) {
            stringstream ss;
            ss << "Yaw: " << fixed << setprecision(1) << display_yaw 
               << "  Pitch: " << display_pitch << "  Dist: " << display_distance << "m";
            putText(display_frame, ss.str(), Point(10, 30), 
                    FONT_HERSHEY_SIMPLEX, 0.6, Scalar(0, 255, 0), 2);
            if (send.shoot) {
                putText(display_frame, "FIRE!", Point(10, 60), 
                        FONT_HERSHEY_SIMPLEX, 0.8, Scalar(0, 0, 255), 2);
            }
        } else {
            putText(display_frame, "No Target", Point(10, 30), 
                    FONT_HERSHEY_SIMPLEX, 0.6, Scalar(0, 0, 255), 2);
        }

        // ================= 串口状态 =================
        string serial_status = serial_ok ? "SERIAL OK" : "SERIAL LOST";
        putText(display_frame, serial_status,
                Point(10, 100),
                FONT_HERSHEY_SIMPLEX,
                0.6,
                serial_ok ? Scalar(0, 255, 0) : Scalar(0, 0, 255),
                2);
        // 显示 (传入彩色图 display_frame)
        // detector.drawResults(display_frame, armors);
        imshow("Infantry Vision", display_frame);
     
       // ===== 新增结束 =====
       // imshow("Infantry Vision", undistorted_frame);
    }

    destroyAllWindows();
    return 0;
}
