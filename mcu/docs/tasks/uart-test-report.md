# USB 串口（UART3 + CH340）测试结果

> 来源：2026-12-19 在测试工程 `../main_control_test` 完成（固件 `test_uart.cpp` + PC 脚本
> `serial_tool/uart_test.py`）。**本轮只测试 USB 串口**，UART_COMM / UART_BLE 未在本轮验证。
> 本工程（`main_control`）源码未改动，仅同步测试结论。

## 被测链路

| 项目 | 内容 |
|---|---|
| 串口 | UART3：TX=PB12 / RX=PB13，115200 8N1 |
| 物理链路 | 板载 CH340 USB → PC `/dev/ttyUSB0`（`1a86:7523`） |
| 测试工程固件 | `main_control_test` `User/Driver/test/test_uart.cpp`（UART3 中断接收 + 中断发送回显） |
| PC 脚本 | `main_control_test/serial_tool/uart_test.py` |
| 日期 | 2026-12-19 |

## 测试方法

1. J-Link 写 `uart_test_cmd = 1` 启动 UART3 回显（`uart_test_cmd = 9` 停止并恢复默认配置）。
2. 运行：

   ```bash
   python3 serial_tool/uart_test.py --port /dev/ttyUSB0 --baud 115200 --frames 100
   ```

   - 单帧：长度 1 / 4 / 16 / 64 / 128 字节 × 数据模式全 0 / 全 FF / 递增 / 随机（共 20 帧）；
   - 连续流：100 帧 × 16 字节递增数据拼成一条流，整体比对回显。
3. 固件计数：`uart_test_rx_bytes` / `uart_test_tx_bytes` / `uart_test_overflow`。

## 结果

```text
[ OK ] len=1/4/16/64/128 x zero/ff/inc/rand (20 帧)
[ OK ] burst 100 frames x 16 bytes
port=/dev/ttyUSB0 baud=115200 frames=120 ok=120 timeouts=0 mismatch_bytes=0 rx_bytes=2452
RESULT: PASS
```

固件计数：`rx_bytes=2452`、`tx_bytes=2452`、`overflow=0`，与 PC 侧收发字节数一致。

结论：

- UART3 ↔ CH340 ↔ PC 的 115200 8N1 双向硬件链路正常；
- 中断接收（每字节回调入环形缓冲）+ 中断发送（`TransmitAdd`）连续流无丢字节、无错字节；
- UART RX 内部上拉有效（空闲不触发 BUSY 卡死）。

## 对 main_control 的意义与待办

- `main_control` 使用同一块板子的 UART3（PB12/PB13 板载 CH340）作为调试口，本次结果说明该硬件链路与
  115200 配置可用，无需修改。
- **未验证**：`main_control` 的 `UART_BLE` 420000 8N1（CRSF 接收机）与 `UART_COMM` 实际收发；
  测试工程当前 `UART_BLE` 仍为 115200，本轮未对其做 420000/回环验证。如需确认 CRSF 波特率，
  需后续单独接接收机/回环或逻辑分析仪测试。
- 测试工程完整记录见 `../main_control_test/docs/tasks/bringup-2026-12-18.md` 与
  `../main_control_test/docs/tasks/hardware-test.md`。
