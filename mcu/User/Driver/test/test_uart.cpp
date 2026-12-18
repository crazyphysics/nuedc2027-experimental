/**
 * @file test_uart.cpp
 * @author lyh
 * @date 2026-12-19
 * @brief UART3(CH340/USB) 回显测试
 *
 * 由 J-Link 写 uart_test_cmd 触发, TaskLoop 里通过 UartTestLoop() 处理:
 *   1 = 启动 UART3(115200) 中断接收 + 中断发送回显模式
 *   9 = 停止回显并恢复 UART3 默认配置
 * PC 端用 serial_tool/uart_test.py 发送数据并校验回显; 计数用 uart_test_* 读取。
 */
#include "ti_msp_dl_config.h"

#include <cstdint>

#include "bsp.h"
#include "drv_uart.h"

extern "C"
{
volatile uint32_t uart_test_cmd = 0;       // 测试命令: 0=空闲, 1=启动回显, 9=停止回显
volatile uint32_t uart_test_active = 0;    // 1 = UART3 回显模式运行中
volatile uint32_t uart_test_rx_bytes = 0;  // 回显收到的字节数
volatile uint32_t uart_test_tx_bytes = 0;  // 已交给中断发送的字节数
volatile uint32_t uart_test_overflow = 0;  // 环形缓冲溢出次数
}

namespace
{

constexpr uint16_t kEchoRingSize = 512u;

volatile uint8_t echo_ring[kEchoRingSize] = {};
volatile uint16_t echo_head = 0;  // ISR 写指针
volatile uint16_t echo_tail = 0;  // 主循环读指针

/**
 * @brief UART3 接收中断回调: 每收到 1 字节放进环形缓冲
 * @param rx_data 数据指针
 * @param len 数据长度(此处固定为 1)
 */
void OnUart3EchoRx(uint8_t *rx_data, uint16_t len)
{
    for (uint16_t i = 0; i < len; ++i)
    {
        const uint16_t next = static_cast<uint16_t>((echo_head + 1u) % kEchoRingSize);
        if (next == echo_tail)
        {
            uart_test_overflow++;
            continue;
        }
        echo_ring[echo_head] = rx_data[i];
        echo_head = next;
        uart_test_rx_bytes++;
    }
}

/**
 * @brief 启动 UART3 回显(115200, 中断收发)
 */
void StartUart3Echo(void)
{
    SYSCFG_DL_UART3_init();

    echo_head = 0;
    echo_tail = 0;
    uart_test_rx_bytes = 0;
    uart_test_tx_bytes = 0;
    uart_test_overflow = 0;

    uart3.Init(drv::Uart::Mode::Interrupt, drv::Uart::Mode::Interrupt);
    uart3.SetRxCallback(OnUart3EchoRx);
    uart3.SetRxModeInterrupt(1u);

    uart_test_active = 1u;
}

/**
 * @brief 停止 UART3 回显并恢复默认配置
 */
void StopUart3Echo(void)
{
    uart_test_active = 0u;
    uart3.StopReceive();
    uart3.SetRxCallback(nullptr);
    SYSCFG_DL_UART3_init();
}

/**
 * @brief 主循环轮询回显: 从环形缓冲取连续段用中断发送发回
 */
void PollUart3Echo(void)
{
    const uint16_t head = echo_head;
    const uint16_t tail = echo_tail;
    if (head == tail)
    {
        return;
    }

    uint16_t chunk = (head > tail) ? static_cast<uint16_t>(head - tail)
                                   : static_cast<uint16_t>(kEchoRingSize - tail);
    if (chunk > 64u)
    {
        chunk = 64u;
    }

    // ISR 只写 head 方向, 这一段 tail 数据在 head 追上之前不会被覆盖
    const uint8_t *src = const_cast<const uint8_t *>(&echo_ring[tail]);

    if (uart3.TransmitAdd(src, chunk) == drv::Uart::kOk)
    {
        echo_tail = static_cast<uint16_t>((tail + chunk) % kEchoRingSize);
        uart_test_tx_bytes += chunk;
    }
}

} // namespace

/**
 * @brief 在 TaskLoop 中轮询处理串口测试命令并维持 UART3 回显
 */
extern "C" void UartTestLoop(void)
{
    const uint32_t cmd = uart_test_cmd;
    if (cmd != 0u)
    {
        uart_test_cmd = 0u;
        switch (cmd)
        {
        case 1u:
            if (uart_test_active == 0u)
            {
                StartUart3Echo();
            }
            break;

        case 9u:
            if (uart_test_active != 0u)
            {
                StopUart3Echo();
            }
            break;

        default:
            break;
        }
        return;
    }

    if (uart_test_active != 0u)
    {
        PollUart3Echo();
    }
}
