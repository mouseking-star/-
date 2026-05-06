#ifndef SK_HPP
#define SK_HPP

#include <iostream>
#include <string>
#include <vector>
#include <stdint.h>

// ⚠️ 关闭结构体填充（非常重要）
// 防止PC和STM32数据错位

#pragma pack(push,1)

// 发送数据（PC → STM32）

struct SendData
{
    float servo1_pitch;  // 舵机1（俯仰）
    float servo2_pitch;  // 舵机2（俯仰）
    float servo3_yaw;    // 舵机3（偏航）
    uint8_t shoot;       // 电机（发射）
   // uint8_t valid;
};

// 接收数据（STM32 → PC）

struct RecvData
{
    uint8_t mode;          // 当前模式
    float bullet_speed;    // 子弹速度
    uint8_t lock;          // 是否锁定

    float current_pitch;   // 当前俯仰角（舵机反馈）
    float current_yaw;     // 当前偏航角（可选）
};

#pragma pack(pop)

// 串口类

class SerialPort
{
public:
    SerialPort();
    ~SerialPort();

    // 打开串口
    bool openPort(const std::string &port_name = "/dev/ttyAMA0", int baudrate = 115200);
    // 关闭串口
    void closePort();

    // 发送数据
    bool sendData(const SendData &data);

    // 接收数据
    bool receiveData(RecvData &data);

    bool isOpen() const{ return fd != -1;};

private:
    int fd; // 串口文件描述符

    // 配置串口参数
    bool setOpt(int baudrate);

    //读取指定字节数
    bool readBytes(uint8_t*buf,int len,int timeout_ms = 500);

    // 校验函数（当前用 XOR，可改 CRC）
    uint8_t calcChecksum(const std::vector<uint8_t> &data);

};

#endif