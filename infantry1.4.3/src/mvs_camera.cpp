#include "mvs_camera.hpp"
#include <string.h>
#include <stdio.h>
#include <opencv2/opencv.hpp>

// 构造函数：初始化所有变量
MvsCamera::MvsCamera() {
    m_handle = nullptr;
    m_is_opened = false;
    m_is_grabbing = false;
    m_pBuf = nullptr;
    m_nBufSize = 0;
}

// 析构函数：自动释放资源
MvsCamera::~MvsCamera() {
    close();
}

// 打开相机 + 参数配置
bool MvsCamera::open(int width, int height, double exposure, double gain) {
    int nRet = MV_OK;
    MV_CC_DEVICE_INFO_LIST stDeviceList;
    memset(&stDeviceList, 0, sizeof(MV_CC_DEVICE_INFO_LIST));

    // 1. 枚举设备
    nRet = MV_CC_EnumDevices(MV_USB_DEVICE, &stDeviceList);
    if (MV_OK != nRet || stDeviceList.nDeviceNum == 0) {
        printf("[MVS] 未找到相机！\n");
        return false;
    }
    printf("[MVS] 找到 %d 台相机，使用第0台\n", stDeviceList.nDeviceNum);

    // 2. 创建句柄
    nRet = MV_CC_CreateHandle(&m_handle, stDeviceList.pDeviceInfo[0]);
    if (MV_OK != nRet) {
        printf("[MVS] 创建句柄失败！\n");
        return false;
    }

    // 3. 打开设备
    nRet = MV_CC_OpenDevice(m_handle);
    if (MV_OK != nRet) {
        printf("[MVS] 打开相机失败！\n");
        MV_CC_DestroyHandle(m_handle);
        m_handle = nullptr;
        return false;
    }
    m_is_opened = true;

    // ==========================================
    // 【修改点 1】设置像素格式为 Mono8 (灰度单通道)
    // ==========================================
    MV_CC_SetEnumValue(m_handle, "PixelFormat", PixelType_Gvsp_Mono8);

    // 5. 设置分辨率
    MV_CC_SetIntValue(m_handle, "Width", width);
    MV_CC_SetIntValue(m_handle, "Height", height);

    // 6. 设置曝光手动 + 曝光值
    MV_CC_SetEnumValue(m_handle, "ExposureAuto", 0);
    MV_CC_SetFloatValue(m_handle, "ExposureTime", exposure);

    // 7. 设置增益手动 + 增益值
    MV_CC_SetEnumValue(m_handle, "GainAuto", 0);
    MV_CC_SetFloatValue(m_handle, "Gain", gain);

    // ==========================================
    // 【修改点 2】分配图像缓存 (灰度图只需要 1 byte/pixel)
    // ==========================================
    m_nBufSize = width * height * 1; 
    m_pBuf = new unsigned char[m_nBufSize];
    memset(m_pBuf, 0, m_nBufSize);

    // 9. 开始取流
    nRet = MV_CC_StartGrabbing(m_handle);
    if (MV_OK != nRet) {
        printf("[MVS] 取流启动失败！\n");
        close();
        return false;
    }

    m_is_grabbing = true;
    printf("[MVS] 相机开启成功 (灰度模式)：%dx%d 曝光%.1f 增益%.2f\n",
           width, height, exposure, gain);
    return true;
}

// ======================= 【修复核心：安全取流】 =======================
bool MvsCamera::getFrame(cv::Mat& frame) {
    if (!m_is_grabbing || !m_handle) return false;

    MV_FRAME_OUT stOutFrame = {0};
    int nRet = MV_CC_GetImageBuffer(m_handle, &stOutFrame, 100);

    // 取流失败直接返回
    if (MV_OK != nRet) {
        return false;
    }

    // 空图像直接释放
    if (stOutFrame.pBufAddr == nullptr || stOutFrame.stFrameInfo.nWidth == 0) {
        MV_CC_FreeImageBuffer(m_handle, &stOutFrame);
        return false;
    }

    // ====================== 关键修复：深拷贝！不直接使用原始指针 ======================
    int w = stOutFrame.stFrameInfo.nWidth;
    int h = stOutFrame.stFrameInfo.nHeight;

    // ==========================================
    // 【修改点 3】直接构建单通道 Mat，无需颜色转换
    // ==========================================
    // 创建单通道 Mat (CV_8UC1) 并直接拷贝数据
    cv::Mat gray_mat(h, w, CV_8UC1);
    memcpy(gray_mat.data, stOutFrame.pBufAddr, w * h * 1);

    // 直接赋值给输出 frame，不再需要 cvtColor
    gray_mat.copyTo(frame);

    // 立刻释放MVS缓存（必须！）
    MV_CC_FreeImageBuffer(m_handle, &stOutFrame);

    return true;
}

// 关闭相机，释放所有资源
void MvsCamera::close() {
    if (m_is_grabbing) {
        MV_CC_StopGrabbing(m_handle);
        m_is_grabbing = false;
    }
    if (m_is_opened) {
        MV_CC_CloseDevice(m_handle);
        m_is_opened = false;
    }
    if (m_handle != nullptr) {
        MV_CC_DestroyHandle(m_handle);
        m_handle = nullptr;
    }
    if (m_pBuf != nullptr) {
        delete[] m_pBuf;
        m_pBuf = nullptr;
    }
}
