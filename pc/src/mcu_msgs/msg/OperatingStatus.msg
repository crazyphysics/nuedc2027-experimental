# 对应协议上行帧 OperatingStatus (0x03)
float64 battery_level            # 电池电量, 0~100

# 循迹状态, 语义由上层定义, 原样透传
uint8 track_status

# 外设状态位, 与 PERIPH_* 常量按位与判断
uint8 periph_status

# 运行状态, 语义由上层定义, 原样透传
uint8 running_status

# target_* 单位统一为国际单位制
float64 target_linear_velocity   # 目标线速度, m/s
float64 target_angular_velocity  # 目标角速度, rad/s

# periph_status 位定义: 置 1 表示对应外设正常
uint8 PERIPH_IMU = 1             # bit0: IMU
uint8 PERIPH_COMM0 = 2           # bit1: 通信口 0
uint8 PERIPH_COMM1 = 4           # bit2: 通信口 1
uint8 PERIPH_COMM_SPP = 8        # bit3: 蓝牙 SPP 通信
uint8 PERIPH_MOTOR_LEFT = 16     # bit4: 左电机
uint8 PERIPH_MOTOR_RIGHT = 32    # bit5: 右电机
uint8 PERIPH_EEPROM = 64         # bit6: EEPROM (MAGIC 自检通过)
