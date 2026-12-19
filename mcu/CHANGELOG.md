# Changelog

本文件记录 MSPM0G3507 下位机固件（`mcu/`）的重要变更。

## [1.1.0] - 2026-12-20

完成指示灯与提示音系统，并补充电机堵转检测。

### 指示灯与提示音

- 新增 `mod::Indicators`，通过构造函数注入 5 颗 LED 和 `dev::Midi`，统一管理显示和提示音。
- LED 分配：
  - `LED_BLE`：遥控链路在线常亮、离线熄灭；
  - `LED_COMM`：正常常亮、上电校准慢闪（1 s）、故障快闪（200 ms）；
  - `LED_PWR_1/2/3`：电量三格（>=75% 三格、>=50% 两格、>=10% 一格、<10% 三格快闪），
    按实物顺序将 PWR1/PWR3 逻辑交换。
- 提示音覆盖：开机成功/失败、链路上线/离线、低电量（进入 <10% 响一次）、
  通用故障（进入时响一次）、电机堵转（持续每 0.8 s 重复）。
- 提示音默认按 MIDI 队列顺序播放；新增 `SetSoundPreempt(true)` 可切换为优先级抢占，
  抢占优先级：故障 > 电机堵转 > 低电量 > 链路变化 > 开机音效。
- 开机成功/失败提示音从 `dev_music` 移植到 `mod_indicators`，不再使用音乐模块的提示音数据。
- 1 ms 定时回调提前注册，上电校准期间 `LED_COMM` 慢闪可见；控制回调在初始化完成前不执行。

### 电机堵转检测

- `mod::Chassis` 新增 `StallConfig`，三个阈值均可通过 `SetStallConfig()` 配置：
  - `duty_threshold = 0.3f`：PID 输出占空比绝对值阈值；
  - `speed_threshold = 20.0f`：电机轴角速度绝对值阈值（rad/s）；
  - `duration_ms = 300`：条件持续时间阈值。
- 满足 `|占空比| >= 阈值 && |速度| <= 阈值` 并持续超过时间阈值后判定对应轮堵转；
  条件消失后自动解除。
- 堵转轮对应的 `periph_status` 电机状态位清 0，并触发堵转提示音。

## [1.0.0] - 2026-12-19

首个整车业务固件版本：工程从纯硬件自检切换为集成 `Robot` 业务固件，
协议升级为国际单位制浮点载荷，补齐 MiniPC 100Hz 遥测、IMU 业务层、
电池采样和 EEPROM 驱动接口。

### 整车业务与驱动

- 从旧工程同步 `Robot`、底盘、CRSF、调试命令行和电机速度环等业务代码。
- 电机 PWM 恢复为整车配置：A/B1 通道 20 kHz，B2 通道 40 kHz；
  `UART_BLE` 恢复为 CRSF 使用的 420000 波特率。
- 总线栈大小由 512 B 增至 2048 B，修复 10 ms 中断中遥测路径栈溢出。
- 10 ms 控制周期：遥控链路存活检测、速度目标限幅、底盘 PID 更新、
  KEY1 测试覆盖；低电量（<10%）时拒绝速度目标并清除电机状态位。

### 通信协议

- 载荷物理量由 `int16` 定点改为 IEEE 754 `float`，单位统一为 SI：
  - `MotionSensing` 32 B（轮速 m/s、加速度 m/s²、角速度 rad/s）；
  - `OperatingStatus` 12 B（目标线速度 m/s、目标角速度 rad/s）；
  - `ControlCommand` 8 B（目标线速度 m/s、目标角速度 rad/s）。
- 协议库迁移到 `../shared/Protocol`，MCU 与上位机共用。
- `OperatingStatus.periph_status` bit6 定义为 `kPeriphEeprom`，
  表示 EEPROM 总 MAGIC 自检通过。
- MiniPC 串口（UART3）改为收发 DMA；RX 由主循环轮询 DMA 已搬运字节，
  避免 RX 超时中断无法触发导致掉线；TX 两帧合并一次发送。
- MiniPC 模式每 10 ms 上报 `MotionSensing` + `OperatingStatus`，即 100Hz。

### IMU 业务模块

- 新增 `mod::Imu`，构造时注入 `dev::ICM42670`，`Robot` 只持有模块对象。
- 每次上电以 100 Hz 采集 100 帧陀螺仪数据估计三轴零偏，约 1 秒，期间需保持静止。
- 输出校准后的六轴数据；滤波/姿态融合接口 `ApplyFilter()` 已预留，当前直接透传。

### 电池采样

- 新增 `dev::Battery`，使用 ADC_PWR（PA27）测量 1/11 分压电源，
  补充采样时间配置解决 ADC 读数恒为 0。
- 按 3S 锂电标准换算电量：9.0V 为 0%，12.6V 及以上为 100%。
- 电压采用可配置滑动窗口均值滤波，默认 8 点（约 0.8 秒），
  支持 `SetAverageWindow(1~32)`。

### EEPROM（仅驱动接口）

- 新增 `drv::I2c`（I2C0 阻塞轮询）和 `dev::Eeprom`（24C32/24C64，16 位地址、32 B 页写）。
- 上电读取前 20 字节总 MAGIC NUMBER 进行自检；不匹配时拒绝写入。
- 前 32 字节为保护/保留区，写入驱动层直接拒绝；应用数据从偏移 32 开始。
- **当前仅提供驱动和接口，尚未接入任何 EEPROM 业务读写逻辑**；
  后续的定长记录（magic/版本/CRC）和具体存储内容待实现。

### 已知限制

- EEPROM 未接入业务读写。
- 循迹状态、运行状态字段仍无实际语义。
- IMU 滤波接口为空实现。
- `KEY1` 测试按键的 50% 固定占空比仍会覆盖离线/低电量保护。
- MiniPC/CRSF 方向与手感、最终 PID 参数仍待实车确认。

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
