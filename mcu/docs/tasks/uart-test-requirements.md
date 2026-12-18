# 串口测试需求（任务书）

> 目标工程：`main_control_test`（硬件测试工程）。
> **不要修改 `../main_control`**；本任务只在测试工程内完成固件测试、PC 脚本和文档记录。
> 执行前先读：`docs/progress.md`、`docs/tasks/hardware-test.md`、`docs/tasks/bringup-2026-12-18.md`。

## 0. 背景

- 测试工程已完成：自动驱动自检 23/23、IMU（WHO_AM_I=0x67）、电机/编码器/PID 实测。
- **串口尚未做真实收发验证**：
  - 自检 18/19 只在 `UART_COMM` 上发送 `TEST`，没有验证对端是否收到；
  - 自检 20/21 只验证 `UART_BLE` 的 DMA 通道启停，不是真实收发；
  - `UART3`（板载 CH340/USB）没有被任何自检使用。
- 板子 USB 口已连电脑：PC 端可见 `/dev/ttyUSB0`（CH340，`1a86:7523`），当前用户属于 `dialout`，可用 pyserial 打开。
- 目标：补充可重复的**三路 UART 真实收发测试**（固件 + PC 脚本 + 结果文档）。

## 1. 被测串口

| 串口 | TX / RX | SysConfig 实例 | 测试工程波特率 | 物理接口 |
|---|---|---|---|---|
| UART3 | PB12 / PB13 | `UART3` | 115200 8N1 | 板载 CH340 → PC `/dev/ttyUSB0` |
| UART_COMM | PA21 / PA22 | `UART_COMM` | 115200 8N1 | 右上 GH1.25-4P（含 5V，注意别接反） |
| UART_BLE | PB6 / PB7 | `UART_BLE` | 115200 8N1 | 左上 4P（蓝牙模块/CRSF 接收机） |

补充信息：

- 三路 RX 均已在 SysConfig 开启内部上拉（**必须保留**；否则悬空时 `STAT.BUSY` 卡死阻塞发送，详见 `bringup-2026-12-18.md` 2.3 节）。
- `../main_control` 中 `UART_BLE` 已改为 **420000 8N1** 用于 CRSF 接收机；测试工程当前仍是 115200，需要单独验证 420000 下的收发（见 R3）。
- 测试工程不解析协议帧，串口测试按**原始字节**进行。

## 2. 需求

### R1 UART3 + CH340 + PC：收发闭环（最高优先级）

- 固件侧：
  - 让 `UART3` 具备可验证的收发行为，二选一或都做：
    1. **回显模式**：中断收到任意字节后立即原样发回（连续多字节/大帧不能丢字节）；
    2. **周期发送模式**：例如每 100 ms 或 1 s 发送带递增序号/固定 pattern 的测试帧，用于验证 TX 和 PC 接收。
  - 覆盖中断接收 + 中断/轮询发送；确认 RX FIFO 排空，连续数据不丢。
- PC 侧：
  - 提供 pyserial 自动测试脚本（建议放 `serial_tool/` 下，例如 `serial_tool/uart_test.py`）；
  - 打开 `/dev/ttyUSB0`，115200 8N1，发送多组数据并校验回显/接收：
    - 长度：1、4、16、64、128 字节；
    - 内容：全 `0x00`、全 `0xFF`、递增、随机；
    - 连续多帧（建议 ≥100 帧）统计错字节/丢帧/超时。
- 验收：所有测试数据回显/接收完全一致，无丢字节、无 BUSY 卡死、脚本可重复运行。

### R2 UART_COMM 真实收发

- 物理连接：短接 PA21/PA22（TX-RX 自回环），或外接 USB-TTL（TX/RX 交叉，3.3 V 电平）。
- 固件侧：
  - 增加真实回环自检或在自检 18/19 基础上接收比对：发送已知 pattern → 等待 RX 中断收到 → 逐字节比对，结果写入全局变量（建议 `uart_test_*` 或复用 `drv_test_*` 并更新项数）；
  - 覆盖轮询发送、中断发送、中断接收。
- 验收：发送长度和内容与接收完全一致；现有自检 18/19 仍通过。

### R3 UART_BLE 实际收发与 420000 兼容性

- 先在当前 115200 下用回环/USB-TTL/蓝牙模块验证真实收发（不只看 DMA 通道状态）。
- 再验证 **420000 8N1**（对应 `main_control` 的 CRSF 配置）：
  - 短接 PB6/PB7 回环，或 USB-TTL/逻辑分析仪测量；
  - 验证多组数据收发一致、波特率误差满足串口容限（通常 <±2%~3%）；
  - 测试完成后说明测试工程 `my_board.syscfg` 的 `UART_BLE` 最终波特率应保留 115200 还是改 420000（及原因）。
- 验收：115200 与 420000 下均有真实收发结果记录；DMA 自测 20/21 仍 PASS 或说明影响。

### R4 测试代码组织

- 建议新增 `User/Driver/test/test_uart.cpp`（弱符号入口由 `TaskInit()` 调用，或类似 `test_motor.cpp` 用 J-Link 写命令触发），**不要破坏现有 23 项自检与 IMU 自检**。
- 结果变量（如 `uart_test_*`）要有注释并写入文档，便于 J-Link 读取。
- 若采用上电自动回显，注意现有 `DrvTestInit()` + `ImuTestInit()` 阻塞时间约数秒，以及 PC 打开串口的时机；必要时用 J-Link 命令开启测试模式。
- 不改动无关模块/驱动。

### R5 PC 脚本与文档

- 在 `serial_tool/` 增加或扩展自动测试脚本：命令行指定端口/波特率、发送与校验、超时处理、结果汇总。
- 更新文档并记录实测结果（时间、固件 commit、烧录文件、命令、每项结果、失败现象）：
  - `docs/progress.md`
  - `docs/tasks/hardware-test.md`
  - `User/Driver/test/report.md`（或新增串口测试报告）
- 已知问题/限制也写入文档。

## 3. 环境与操作提示

```bash
cd /media/lyh/Data/Ubuntu/ti/nuedc/main_control_test
./syscfg-gen.sh
cmake --preset tiarmclang
cmake --build build
jlink-flash -d MSPM0G3507 -f build/my_board.elf
```

- **烧录前确认烧的是 `main_control_test/build/my_board.elf`**，不要误烧 `main_control` 的固件（当前 `main_control` 可能处于 debug 模式）。
- 串口：`/dev/ttyUSB0`（CH340），Python 3 + pyserial 检查：

  ```bash
  python3 -c "import serial; s=serial.Serial('/dev/ttyUSB0',115200,timeout=0.2); print(s.name); s.close()"
  ```

- UART_COMM 连接器含 5V：只使用 TX/RX/GND，避免 5V 与信号线接反。
- 回环时先确认 TX/RX 引脚位置；串口无输出时先查线序、共地、RX 内部上拉。
- 测试期间避免同时做电机转动测试（防止电源/线束干扰）。

## 4. 交付物

1. 测试固件改动（`User/Driver/test/`、必要的 `User/Task/`/`CMakeLists.txt`）。
2. PC 自动测试脚本（`serial_tool/`）。
3. 通过/失败结果记录与文档更新。
4. 若修改了 `my_board.syscfg`/`Core/`，说明原因并重新生成验证。

## 5. 验收清单

- [ ] UART3 ↔ PC `/dev/ttyUSB0` 115200 回显/收发测试通过（含多长度、多帧、随机数据）
- [ ] UART_COMM 回环真实收发测试通过
- [ ] UART_BLE 115200 真实收发测试通过
- [ ] UART_BLE 420000 收发/波形验证通过（并给出波特率保留结论）
- [ ] 原有 23 项自检、IMU 自检无回归
- [ ] 测试步骤与结果已写入文档，可被他人复现
