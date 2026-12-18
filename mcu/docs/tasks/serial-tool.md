# 串口调试脚本（自检工程）

## 用途

`serial_tool/` 在本工程中只用于 **UART 原始收发测试**：

- 观察 UART3（板载 CH340）输出
- UART_COMM 回环/波形验证
- 蓝牙 SPP（`/dev/rfcomm1`）链路测试

> 本工程不编译协议解析与蓝牙控制业务，`serial_tool.py` 里的
> ControlCommand / LedTest 等协议菜单**不会**触发固件动作；这些功能属于 `main_control`。
> `send_control.py` 同样面向 `main_control`，在本工程中只发字节，不控制底盘。

## 脚本

| 文件 | 作用 |
|---|---|
| `serial_tool.py` | curses 串口收发界面，可发原始字节/协议帧 |
| `send_control.py` | 面向整车固件的 ControlCommand 连续发送（本工程不适用） |
| `selftest.py` | 无硬件协议自测 |
| `socat_loopback.sh` | 虚拟串口回环 |

## UART3 / UART_COMM 原始收发

```bash
cd serial_tool
python3 serial_tool.py --port /dev/ttyUSB0 --baud 115200
```

- UART3 对应板载 CH340 的 USB 口。
- UART_COMM 需要外接 USB-TTL（PA21=TX、PA22=RX）。
- 回环测试：短接目标 UART 的 TX/RX，发送任意字节应原样返回。

## 蓝牙 SPP

```bash
btserial -d jdy31 bind          # 只创建 /dev/rfcomm1，幂等
btserial -d jdy31 status
btserial -d jdy31 test
python3 serial_tool.py --port /dev/rfcomm1 --baud 115200
```

- 用 `bind` 而不是 `connect`：绑定只创建节点，打开串口时才建链。
- 自检固件不解析协议帧；蓝牙链路上能收发原始字节即说明硬件链路正常。

## 常见问题

| 现象 | 排查 |
|---|---|
| `/dev/ttyUSB0` 不存在 | 确认 CH340 驱动；`dmesg | tail` |
| UART_COMM 无回环 | TX/RX 是否交叉短接；PA21/PA22 是否焊好 |
| `/dev/rfcomm1` 打不开 | 先 `btserial bind`；确认模块已配对 |
| 前几帧 Write timeout | rfcomm 建链需要时间，重试即可 |
| 收到的都是乱码 | 波特率/电平；确认 3.3 V |
