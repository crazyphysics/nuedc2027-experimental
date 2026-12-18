# 初版车上下位机通信协议

## 协议定义

uplink:
motion sensing (16 B) :
int16_t encoder_left_velocity;
int16_t encoder_right_velocity;
int16_t imu_accel_x;
int16_t imu_accel_y;
int16_t imu_accel_z;
int16_t imu_gyro_x;
int16_t imu_gyro_y;
int16_t imu_gyro_z;

operating status (8 B) :
uint8_t battery_level;
uint8_t track_status;
uint8_t periph_status;  // imu | comm0 | comm1 | comm_spp | motor_left | motor_right | reserved
uint8_t running_status;
int16_t target_linear_velocity;
int16_t target_angular_velocity;

query response:
pid_params, imu_temp, ...

downlink:
control command (4 B) :
int16_t linear_velocity;
int16_t angular_velocity;

query request:
pid_params, imu_temp, ...

param setter:
...
