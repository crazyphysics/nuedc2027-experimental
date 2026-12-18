/**
 * @file serial_port.cpp
 * @brief 基于 termios 的非阻塞串口封装实现
 */
#include "mcu_serial_bridge/serial_port.hpp"

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>

namespace mcu_serial_bridge
{

namespace
{

/**
 * @brief 将整数波特率转换为 termios 常量
 * @param baud_rate 波特率数值
 * @return 对应的 termios 常量; 不支持返回 B0
 */
speed_t ToSpeed(int baud_rate)
{
    switch (baud_rate)
    {
    case 9600:
        return B9600;
    case 19200:
        return B19200;
    case 38400:
        return B38400;
    case 57600:
        return B57600;
    case 115200:
        return B115200;
    case 230400:
        return B230400;
    case 460800:
        return B460800;
    case 921600:
        return B921600;
    default:
        return B0;
    }
}

} // namespace

SerialPort::~SerialPort()
{
    Close();
}

bool SerialPort::Open(const std::string& device, int baud_rate)
{
    Close();

    const speed_t speed = ToSpeed(baud_rate);
    if (speed == B0)
    {
        return false;
    }

    // O_NOCTTY: 不把串口当作控制终端; O_NONBLOCK: 避免 open 阻塞在载波检测上
    const int fd = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0)
    {
        return false;
    }

    termios tty{};
    if (::tcgetattr(fd, &tty) != 0)
    {
        ::close(fd);
        return false;
    }

    // 原始模式: 关闭回显、规范输入、信号与软件流控
    ::cfmakeraw(&tty);
    tty.c_cflag |= (CLOCAL | CREAD);   // 忽略调制解调器状态, 使能接收
    tty.c_cflag &= ~CSTOPB;            // 1 位停止位
    tty.c_cflag &= ~PARENB;            // 无校验
    tty.c_cflag &= ~CRTSCTS;           // 无硬件流控
    tty.c_cc[VMIN] = 0;                // 读不到数据立即返回
    tty.c_cc[VTIME] = 0;               // 不等待
    ::cfsetispeed(&tty, speed);
    ::cfsetospeed(&tty, speed);

    if (::tcsetattr(fd, TCSANOW, &tty) != 0)
    {
        ::close(fd);
        return false;
    }

    // 清空可能残留的旧数据
    ::tcflush(fd, TCIOFLUSH);

    fd_ = fd;
    return true;
}

void SerialPort::Close()
{
    if (fd_ >= 0)
    {
        ::close(fd_);
        fd_ = -1;
    }
}

bool SerialPort::IsOpen() const
{
    return fd_ >= 0;
}

ssize_t SerialPort::Read(uint8_t* buffer, size_t capacity)
{
    if (fd_ < 0)
    {
        return -1;
    }

    const ssize_t n = ::read(fd_, buffer, capacity);
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
    {
        // 非阻塞模式下暂无数据属于正常情况
        return 0;
    }
    return n;
}

} // namespace mcu_serial_bridge
