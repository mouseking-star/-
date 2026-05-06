#include "fire_control.hpp"

// 构造函数：初始化火力控制器
// 参数 fs: OpenCV 文件存储对象，用于读取配置参数（如丢失阈值）
FireController::FireController(const cv::FileStorage& fs)
{
    manual_on_ = false;          // 初始状态：手动模式关闭
    shooting_ = false;            // 初始状态：不发射
    lost_count_ = 0;              // 初始状态：目标丢失帧数清零
    lost_threshold_ = fs["fire"]["lost_threshold"];
    // 从配置文件中读取“丢失阈值”：当目标连续丢失超过该帧数时，停止发射
}

// 启动手动控制模式
void FireController::start()
{
    manual_on_ = true;  // 启动时默认开始发射
}
// 停止手动控制模式
void FireController::stop()
{
    manual_on_ = false;           // 关闭手动模式开关
    shooting_ = false;            // 同时立即停止发射
}
// 更新火力控制状态
void FireController::update(bool has_target)
{
    // 1. 如果手动模式未开启，直接禁止发射
    if (!manual_on_) {
        shooting_ = false;
        return;
    }
    // 2. 如果手动模式开启，根据是否有目标来更新发射状态
    if (has_target) {
        lost_count_ = 0;          // 重置“丢失计数器”
        shooting_ = true;         // 允许发射
    // 3. 如果未检测到目标
    } else {
        lost_count_++;      // 增加“丢失计数器”
         // 如果连续丢失帧数超过设定的阈值，停止发射（防止误射）
        if (lost_count_ > lost_threshold_) {
            shooting_ = false;
        }
    }
}
// 获取当前是否应该发射的指令
bool FireController::shouldShoot() const
{
    return shooting_;
}
