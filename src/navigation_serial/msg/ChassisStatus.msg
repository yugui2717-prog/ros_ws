std_msgs/Header header

# 下位机状态帧（type 02，30 字节负载）
uint32 device_stamp_ms
uint32 seq
float32 vx
float32 vy
float32 wz
float32 gimbal_yaw
float32 chassis_yaw
uint8 status
uint8 error_code
