# serial_tool —— 串口调试工具

> **本工程是硬件自检固件**，不编译协议解析与蓝牙控制业务。
> 下表中的 ControlCommand / LedTest 等菜单仅用于 `main_control`；
> 在 `main_control_test` 中只能用于原始字节收发与 UART 链路测试。

交互式串口收发菜单：上方实时显示收/发日志，下方固定为菜单与输入区；
接收由一个后台线程持续监听，数据到达立即刷新，不影响正在输入。

## 依赖

- Python 3（本机 3.10）
- pyserial（本机已装 3.5）
- 终端需支持 UTF-8（curses 界面）

## 运行

```bash
# 默认 /dev/ttyUSB0, 115200 8N1
python3 serial_tool.py

# 指定端口/波特率
python3 serial_tool.py --port /dev/ttyUSB0 --baud 115200
```

界面操作：

- 主菜单输入 `1`–`7` 选择帧类型，按提示逐项输入参数，`Enter` 确认；
- 输入中按 `Esc` 返回主菜单，退格删除；
- 发送完成后按 `Enter` 重发同一帧，`Esc` 回主菜单；
- 主菜单按 `r` 重发上一次的帧，`q` 或 `0` 退出。

## 菜单

| 编号 | 类型 | 方向 | 输入 | 当前固件是否生效 |
|---|---|---|---|---|
| 1 | 0x01 ControlCommand 电机控制 | 下行 | 目标线速度、目标角速度（int16） | 否（固件未处理） |
| 2 | 0x02 MotionSensing 运动传感 | 上行 | 16 字节 hex | 否（固件不发送） |
| 3 | 0x03 OperatingStatus 运行状态 | 上行 | 8 字节 hex | 否（固件不发送） |
| 4 | 0x04 QueryRequest 查询请求 | 下行 | hex 载荷（可空） | 否（载荷待定） |
| 5 | 0x05 QueryResponse 查询应答 | 上行 | hex 载荷（可空） | 否（载荷待定） |
| 6 | 0x06 ParamSetter 参数设置 | 下行 | hex 载荷（可空） | 否（载荷待定） |
| 7 | 0x07 LedTest 点灯测试 | 下行 | LED 掩码 | **是，且仅 bit0**（Pwr1，PB9） |

LED 掩码：`bit0 Pwr1=0x01`、`bit1 Pwr2=0x02`、`bit2 Pwr3=0x04`、
`bit3 UartComm=0x08`、`bit4 UartSpp=0x10`。
当前固件只判断 bit0：置位点亮，否则熄灭（所以 `0x02` 会让灯灭）。

## 协议

```
线上帧: 0xA5 | type(1B) | length(1B) | payload | crc16 LE(2B) | 0x5A
CRC: CRC-16/MODBUS，覆盖 type + length + payload，低字节先发
```

已知正确帧：

| 内容 | 帧 |
|---|---|
| LED mask=0x01（亮） | `A5 07 01 01 00 51 5A` |
| LED mask=0x00（灭） | `A5 07 01 00 C1 91 5A` |
| ControlCommand(1, 2) | `A5 01 04 01 00 02 00 F0 96 5A` |

## UART 自动收发测试（`uart_test.py`）

配合 `User/Driver/test/test_uart.cpp` 的 UART3 回显模式使用（J-Link 写 `uart_test_cmd=1` 启动，
`uart_test_cmd=9` 停止）：

```bash
python3 uart_test.py --port /dev/ttyUSB0 --baud 115200 --frames 100
```

- 单帧用例：长度 1/4/16/64/128 字节 × 全 0 / 全 FF / 递增 / 随机，逐帧校验回显；
- 连续流：默认 100 帧 × 16 字节递增数据拼成一条流，整体校验；
- 参数：`--timeout` 单帧超时，默认 0.1 s；输出 `RESULT: PASS/FAIL`，退出码 0/1。
- 2026-12-19 实测结果：120 帧全部通过，`mismatch_bytes=0`、`timeouts=0`、`rx_bytes=2452`。

## 自测（无需硬件）

```bash
cd serial_tool
python3 selftest.py
```

覆盖 CRC、组帧、半帧、粘包、噪声前缀、坏 CRC 重同步、载荷含 `A5/5A`、解码。

## 虚拟串口联调（不接板子）

```bash
# 终端 1：建立 /tmp/ttyA <-> /tmp/ttyB
./socat_loopback.sh

# 终端 2：连接 A 端
python3 serial_tool.py --port /tmp/ttyA

# 终端 3：观察 A 端发出的字节 / 向 B 端注入帧
xxd /tmp/ttyB
printf '\xA5\x07\x01\x01\x00\x51\x5A' > /tmp/ttyB
```

预期：终端 3 能看到脚本发出的完整帧；注入后脚本接收区立即显示
`RX 0x07 LedTest len=1 mask=0x01[Pwr1]` 及 HEX。

## 上板验证

外部 USB-TTL（3.3V TTL）接线：

```
适配器 TX  -> 板 PA22 (UART_COMM RX)
适配器 RX  -> 板 PA21 (UART_COMM TX)
GND        -> GND
```

```bash
python3 serial_tool.py --port /dev/ttyUSB0 --baud 115200
```

菜单 `7` 输入 `1` → LED_PWR_1(PB9) 点亮；输入 `0` → 熄灭。
当前固件不发送上行帧，所以接收区平时没有数据是正常的。

## 发送控制帧（蓝牙）

`send_control.py` 用于向车载蓝牙串口连续发送 ControlCommand：

```bash
# 交互：输入 "linear_mm_s angular_mrad_s"，q 退出
python3 send_control.py

# 直接给定目标，20 Hz 持续发送，Ctrl-C 退出
python3 send_control.py --linear 300 --angular 0

# 3 秒后自动停止
python3 send_control.py --linear 300 --angular 500 --duration 3
```

- 默认端口 `rfcomm1`（即 `/dev/rfcomm1`），默认 20 Hz。
- 若 `/dev/rfcommN` 不存在，脚本会先调用 `btserial -d jdy31 bind` 自动补绑；
  设备别名可用 `--bt-dev` 修改。
- 使用 `rfcomm bind` 而不是 `btserial connect`：`bind` 只创建设备节点、幂等，
  打开串口时才建立连接；`connect` 是前台常驻进程，不适合由脚本启动。
- 固件 500 ms 收不到新命令会清零目标，所以脚本默认连续发送；退出时补发一帧 `0,0`。
- `rfcomm` 设备打开后才开始建立 SPP 连接，最初的几帧可能写超时；脚本会持续重试，
  连续超时约 10 次才退出并提示检查模块供电/配对。

## 文件

- `serial_tool.py` —— 主程序（协议、分帧、串口线程、curses 界面）
- `send_control.py` —— 连续发送 ControlCommand（默认蓝牙 rfcomm1）
- `selftest.py` —— 无硬件自测
- `socat_loopback.sh` —— 虚拟串口回环辅助
