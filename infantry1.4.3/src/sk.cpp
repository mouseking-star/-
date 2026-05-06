#include "sk.hpp"
#include <cstring>
#include <iostream>
#include <cerrno>
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <sys/ioctl.h>

//视觉树莓派与电控的单片机的对接通道

/*  打开串口
    配置串口
    发送数据
    接收数据
    关闭串口
    校验
*/ 

// 构造 / 析构
SerialPort::SerialPort() : fd(-1)//fd为文件符，linux把串口当文件
{
   std::cout << "串口对象已创建" << std::endl;
}//初始化串口未打开，-1

SerialPort::~SerialPort()//自动关闭串口
{
    closePort();
    std::cout << "串口对象已销毁" << std::endl;
}

// 打开串口
                                                                    
bool SerialPort::openPort(const std::string &port_name, int baudrate)
{
    std::cout << "正在打开串口 " << port_name << " ..." << std::endl;
    
    //读写模式|不让串口成为终端控制|非阻塞打开
    fd = open(port_name.c_str(), O_RDWR | O_NOCTTY | O_NDELAY);

    if (fd == -1)
    {
        std::cerr << "串口 " << port_name << " 打开失败: " << strerror(errno) << std::endl;
        return false;
    }              

    std::cout << "串口 " << port_name << " 打开成功，波特率: " << baudrate << std::endl;
    //fcntl(fd, F_SETFL, 0); // 阻塞模式

     // 配置参数
    if (!setOpt(baudrate))
    {
        std::cerr << "串口参数配置失败" << std::endl;
        close(fd);
        fd = -1;
        return false;
    }
    
    std::cout << "串口参数配置完成" << std::endl;
    return true;

}

// 配置串口

bool SerialPort::setOpt(int baudrate)
{
    std::cout << "正在配置串口参数..." << std::endl;
    struct termios options;
    tcgetattr(fd, &options);//获取配置

    // 设置波特率
    speed_t speed;
    switch (baudrate)
    {
        case 115200:   speed = B115200;   break;
        default:     speed = B115200; break;//超过默认115200
    }

    cfsetispeed(&options, speed);//输入
    cfsetospeed(&options, speed);//输出

    options.c_cflag |= (CLOCAL | CREAD); // 本地连接 + 接收
    options.c_cflag &= ~CSIZE; //清除数据位
    options.c_cflag |= CS8;  // 8位数据位
    options.c_cflag &= ~PARENB; // 无校验
    options.c_cflag &= ~CSTOPB; // 1位停止位
    options.c_cflag &= ~CRTSCTS; // 关闭硬件轮控

    options.c_lflag = 0;//原始输入模式
    options.c_iflag = 0;
    options.c_oflag = 0;

    options.c_cc[VMIN]  = 0; //最少1字节
    options.c_cc[VTIME] = 1; // 100ms 超时

    tcflush(fd, TCIFLUSH); //清空缓存

    if (tcsetattr(fd, TCSANOW, &options) != 0)
    {
        std::cerr << "串口参数设置失败" << std::endl;
        return false;
    }

    std::cout << "  波特率: " << baudrate << std::endl;
    std::cout << "  数据位: 8" << std::endl;
    std::cout << "  停止位: 1" << std::endl;
    std::cout << "  校验位: 无" << std::endl;

    return true;
}

// 关闭串口

void SerialPort::closePort()
{
    if (fd != -1)
    {
        std::cout << "正在关闭串口..." << std::endl;
        close(fd);
        fd = -1;
        std::cout << "串口已关闭" << std::endl;
    }
}

// 校验（简单异或）xor

uint8_t SerialPort::calcChecksum(const std::vector<uint8_t> &data)
{
    uint8_t sum = 0;
    for (auto d : data)
        sum ^= d;
    return sum;
}

//连续读取指定字节

bool SerialPort::readBytes(uint8_t* buf, int len,int timeout_ms)
{
    int total = 0;

    while (total < len)
    {
        int n = read(fd, buf + total, len - total);

        if (n <= 0)
            return false;

        total += n;
    }

    return true;
}

// 发送数据

bool SerialPort::sendData(const SendData &data)
{
      if (fd == -1) 
    {
        std::cerr << "发送失败: 串口未打开" << std::endl;
        return false;
    }

    std::vector<uint8_t> buffer;//存储

    buffer.push_back(0xA5); // 帧头
    buffer.push_back(sizeof(SendData));  // 长度
   
    const uint8_t* p =reinterpret_cast<const uint8_t*>(&data);
    
    for (size_t i = 0; i < sizeof(SendData); i++)
    {
        buffer.push_back(p[i]);//拷贝结构体数据
    }

    // 添加校验位
    uint8_t checksum =calcChecksum(buffer);
    buffer.push_back(checksum);

    // 写入串口
   int ret = write(fd, buffer.data(), buffer.size());
    
    if (ret == (int)buffer.size())
    {
        std::cout << "数据发送成功 (" << buffer.size() << " 字节)" << std::endl;
        return true;
    }
    else
    {
        std::cerr << "数据发送失败: 期望 " << buffer.size() 
                  << " 字节，实际发送 " << ret << " 字节" << std::endl;
        return false;
    }
}
// 接收数据（收下位机）

bool SerialPort::receiveData(RecvData &data)
{
    
    if (fd == -1) 
    {
        std::cerr << "接收失败: 串口未打开" << std::endl;
        return false;
    }
    uint8_t head;

    // 找帧头
    while (true)
    {
        if (!readBytes(&head, 1))
            return false;

        if (head == 0xA5)
            break;
    }
    //读长度
    uint8_t len= 0;
    if (!readBytes(&len, 1))
        return false;

    if (len != sizeof(RecvData))
    {
         std::cerr << "数据长度错误: 期望 " << sizeof(RecvData) 
                  << " 字节，收到 " << (int)len << " 字节" << std::endl;
        tcflush(fd, TCIFLUSH);
        return false;
    }
    //读数据体
    std::vector<uint8_t> payload(len);

    if (!readBytes(payload.data(), len))
        return false;
    //读校验位
    uint8_t recv_checksum = 0;

    if (!readBytes(&recv_checksum, 1))
        return false;

    std::vector<uint8_t> check;

    check.push_back(0xA5);
    check.push_back(len);
    check.insert(check.end(), payload.begin(), payload.end());

    //异或校验 XOR
    uint8_t calc = calcChecksum(check);

    if (calc != recv_checksum)
    {
         std::cerr << "校验失败: 计算值 0x" << std::hex << (int)calc 
                  << "，接收值 0x" << (int)recv_checksum << std::dec << std::endl;
        return false;
    }

    memcpy(&data, payload.data(), sizeof(RecvData));//转成结构体

     std::cout << " 数据接收成功 (" << (len + 3) << " 字节)" << std::endl;
    return true;
}
