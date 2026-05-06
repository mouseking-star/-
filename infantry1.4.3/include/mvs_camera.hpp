#pragma once
#include <opencv2/opencv.hpp>
#include "MvCameraControl.h" // 包含 MVS SDK 头文件

class MvsCamera {
private:
    void* m_handle;          // 相机句柄，MVS 所有操作都基于这个句柄
    bool m_is_opened;        // 相机是否打开的标志
    bool m_is_grabbing;      // 是否正在取流的标志
    unsigned char* m_pBuf;   // 用于存储从相机驱动层取出的原始图像数据缓存
    int m_nBufSize;          // 缓存大小

public:
    MvsCamera();
    ~MvsCamera();

    // 打开相机并配置参数 (width, height, exposure, gain)
    bool open(int width = 1280, int height = 1080, 
              double exposure = 5000.0, double gain = 12.0);

    // 获取一帧图像并转换为 OpenCV 的 Mat
    bool getFrame(cv::Mat& frame);

    // 关闭相机
    void close();
};
