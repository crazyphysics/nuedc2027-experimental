# Changelog

本文件记录 **硬件测试固件**（`main_control_test`）的重要变更。
整车业务固件的变更记录见 `main_control/CHANGELOG.md`。

## [0.6.0-test.1] - 2026-12-11

从 `main_control` 同步新板改动，并把工程裁剪为纯硬件自检固件。

### 同步的硬件改动

- 新板引脚：电机 AIN1/AIN2/BIN1/BIN2 = PA1/PA28/PB24/PA23；
  QEI E1A/E1B/E2A/E2B = PA2/PA31/PA30/PA29；
  IMU CS=PA12、INT1=PA14、INT2=PA13、FSYNC=PA15。
- 删除 STBY（新板电机驱动板无此脚）。
- 电机驱动改为 `dev::At8236`（IN1/IN2 + 独立 PWM，慢衰减），删除 `Tb6612`。
- IMU 改为 4 线 SPI Mode 0 + 阻塞读写，删除 SPI DMA/中断/异步状态机；
  SysConfig MOTO4 的硬件 CS0 挂到空闲 PB20，实际片选仍为 PA12 软件控制。
- UART_BLE 仍保留 DMA CH0/CH1 供自检使用。

### 工程裁剪

- `CMakeLists.txt` 只编译 Driver / Device / BSP / Task / 自检源文件。
- 不再编译 Interact / Module / Protocol / MIDI / Music。
- `TaskInit()` 改为 `BspInit()` → `DrvTestInit()` → `ImuTestInit()`。
- `test_icm42670.cpp` 入口改为 `ImuTestInit()`，与驱动自检一起运行。
- 驱动自检新增 SPI 4 线阻塞路径；删除 SPI DMA 用例 24/25。
- EXTI 用例同步新 QEI 引脚极性。

### 文档

- `README.md`、`docs/progress.md`、`docs/tasks/*` 全部按硬件测试重写。
- 删除不再适用的应用层任务文档（interact-app / midi-music / modules）。
- 新增 `docs/tasks/hardware-test.md` 硬件测试清单。

### 验证

- `./syscfg-gen.sh`：0 error
- `cmake --build build`：通过
- 硬件实测：[待完成]，结果记录见 `docs/tasks/hardware-test.md`
