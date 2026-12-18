# 问题报告：MiniPC 模式下位机运行约 1 秒后停止发送遥测（栈溢出）

- **发现日期**：2026-12-19
- **影响范围**：`kRemoteSource == kMiniPc` 且 `kChassisMode != kDebug` 的固件（100 Hz 遥测上报路径）
- **严重程度**：致命，下位机运行后挂死，串口不再输出任何数据，需重新上电

## 现象

上位机 `mcu_serial_bridge` 运行日志表现为：

```
[INFO] 已打开串口 /dev/ttyUSB0
[INFO] 下位机上线: 已收到合法上行帧
[WARN] 下位机离线: 超过 100 ms 未收到合法上行帧     # 约 0.8 ~ 3.5 s 后
```

之后再无“上线”日志，直到下位机重新上电。表现为：下位机启动后先以 100 Hz 正常上报
遥测数据，持续不到几秒即停止。

## 排查过程与证据

1. **上位机侧排除**：用 pty 模拟下位机 100 Hz 连续发送 `MotionSensing` + `OperatingStatus`
   帧，桥接节点可长期在线，无抖动，发布频率 99.98 Hz，上位机解析与串口读取逻辑正常。
2. **串口线抓取**：在节点处于离线状态时，被动只读监听 `/dev/ttyUSB0` 3 秒，
   收到 **0 字节**。说明不是上位机解析失败，而是下位机已经不再发送任何数据。
3. **固件检查**：`User/Task/tsk_config_and_callback.cpp` 中 `OnTimer1ms()` 是 1 ms 定时器
   中断回调，每 10 次（10 ms）调用 `Robot::TimCalculatePeriodElapsedCallback()`，
   该函数在 MiniPC 非调试模式下每次都会调用 `SendTelemetry()` → `Minipc::SendTelemetry()`。

## 根因：10 ms 定时中断上下文中栈溢出

关键代码与配置：

- `Core/device_linker.cmd:35`：

  ```
  --stack_size=512
  ```

  整个固件栈只有 **512 字节**。

- `User/Task/tsk_config_and_callback.cpp`：`OnTimer1ms()` 由 `TimRegister1msCallback` 注册，
  在定时器中断上下文中执行。

- `User/Interact/ita_robot.cpp`：`Robot::TimCalculatePeriodElapsedCallback()` 中：

  ```cpp
  if (kRemoteSource == Robot::RemoteSource::kMiniPc &&
      kChassisMode != mod::Chassis::Mode::kDebug && inited_)
  {
      SendTelemetry();   // 每 10 ms 执行一次（中断上下文）
  }
  ```

- `User/Module/MiniPC/mod_minipc.cpp:92` `Minipc::SendTelemetry()`：

  ```cpp
  uint8_t frames[2 * proto::kMaxWireSize];   // 2 * 261 = 522 字节, 在栈上
  ```

  仅这一个局部数组 522 字节就已超过整个 512 字节的栈；函数内两次调用
  `proto::SerializeFrame`，其内部还有：

  ```cpp
  uint8_t frame[kMaxFrameSize];              // 259 字节, 也在栈上
  ```

  峰值栈占用约为 522 + 259 + 调用帧/寄存器保存 > **800 字节**，远超 512 字节上限。

**后果**：每次 10 ms 定时中断都会把栈冲掉，越界写入向下覆盖相邻 SRAM 中的变量/数据。
初始几次上报仍能发出（所以上位机能短暂看到上线），随后被破坏的内存导致固件跑飞或
挂死，串口从此静默。栈位于 `SRAM (HIGH)`，没有硬件保护，溢出不会触发异常，只表现为
随机死机。

## 修复建议

任选其一或同时实施：

1. **增大栈大小（推荐）**：在 `Core/device_linker.cmd` 中把

   ```
   --stack_size=512
   ```

   改为 `--stack_size=2048`（SRAM 共 32 KB，余量充足）。

2. **避免在栈上分配大缓冲**：将 `Minipc::SendTelemetry()` 中的
   `uint8_t frames[2 * proto::kMaxWireSize]` 改为 `static` 局部变量
   （该函数仅在 10 ms 定时中断单一上下文中调用，无重入问题），或改用低层
   `PackFrame` / `EncodeFrame` 配合静态缓冲逐帧填充，避免 `SerializeFrame`
   内部的 259 字节栈缓冲。

3. 复核其他中断上下文函数（如 1 ms 回调、UART RX 回调）的栈占用，
   512 字节对 Cortex-M0+ 中断嵌套而言过于紧张。

## 备注

- `User/Module/MiniPC/mod_minipc.h` 注释已说明 `SendTelemetry` 内部异步发送，
  但未提示其栈占用；修改栈大小后无需改动接口。
- 该问题与上位机 `mcu_serial_bridge` 无关，仅需修改下位机固件。
