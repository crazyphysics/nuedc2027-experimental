/**
 * @file serial_port.hpp
 * @brief 基于 termios 的非阻塞串口封装
 */
#ifndef MCU_SERIAL_BRIDGE_SERIAL_PORT_HPP
#define MCU_SERIAL_BRIDGE_SERIAL_PORT_HPP

#include <cstddef>
#include <cstdint>
#include <string>

namespace mcu_serial_bridge
{

/**
 * @brief ttyUSB 等字符设备串口封装, 8N1, 无流控, 非阻塞读
 */
class SerialPort
{
public:
    SerialPort() = default;

    /**
     * @brief 析构时自动关闭串口
     */
    ~SerialPort();

    SerialPort(const SerialPort&) = delete;
    SerialPort& operator=(const SerialPort&) = delete;

    /**
     * @brief 打开并配置串口
     * @param device    设备路径, 如 /dev/ttyUSB0
     * @param baud_rate 波特率, 需为系统支持的标准值
     * @return 成功返回 true
     */
    bool Open(const std::string& device, int baud_rate);

    /**
     * @brief 关闭串口, 未打开时无操作
     */
    void Close();

    /**
     * @brief 查询串口是否处于打开状态
     * @return 已打开返回 true
     */
    bool IsOpen() const;

    /**
     * @brief 非阻塞读取当前可用的字节
     * @param buffer   输出缓冲
     * @param capacity 缓冲容量
     * @return 读到的字节数 (可能为 0); 出错返回 -1
     */
    ssize_t Read(uint8_t* buffer, size_t capacity);

    /**
     * @brief 发送全部字节, 内部处理非阻塞写与短写
     * @param data   待发送数据
     * @param length 字节数
     * @return 全部发送成功返回 true; 失败返回 false, 原因见 LastError()
     */
    bool Write(const uint8_t* data, size_t length);

    /**
     * @brief 查询最近一次 Open/Read 失败时的 errno
     * @return errno 值; 未失败过返回 0
     */
    int LastError() const;

private:
    // 串口文件描述符, -1 表示未打开
    int fd_ = -1;
    // 最近一次 Open/Read 失败时的 errno
    int last_errno_ = 0;
};

} // namespace mcu_serial_bridge

#endif // MCU_SERIAL_BRIDGE_SERIAL_PORT_HPP
