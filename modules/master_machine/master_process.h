#ifndef MASTER_PROCESS_H
#define MASTER_PROCESS_H

#include "bsp_usart.h"
#include "seasky_protocol.h"
#include <stddef.h>

#define VISION_RECV_SIZE 18u // 当前为固定值,36字节
#define VISION_SEND_SIZE 36u
#define RESCUE_RECV_SIZE 160u
#define RESCUE_SEND_SIZE 160u
#define RESCUE_PERIOD_MS 10U
#define RESCUE_CONTROL_TIMEOUT_MS 200U

#pragma pack(1)
typedef enum
{
	NO_FIRE = 0,
	AUTO_FIRE = 1,
	AUTO_AIM = 2
} Fire_Mode_e;

typedef enum
{
	NO_TARGET = 0,
	TARGET_CONVERGING = 1,
	READY_TO_FIRE = 2
} Target_State_e;

typedef enum
{
	NO_TARGET_NUM = 0,
	HERO1 = 1,
	ENGINEER2 = 2,
	INFANTRY3 = 3,
	INFANTRY4 = 4,
	INFANTRY5 = 5,
	OUTPOST = 6,
	SENTRY = 7,
	BASE = 8
} Target_Type_e;

typedef struct
{
	Fire_Mode_e fire_mode;
	Target_State_e target_state;
	Target_Type_e target_type;

	float pitch;
	float yaw;
} Vision_Recv_s;

typedef enum
{
	COLOR_NONE = 0,
	COLOR_BLUE = 1,
	COLOR_RED = 2,
} Enemy_Color_e;

typedef enum
{
	VISION_MODE_AIM = 0,
	VISION_MODE_SMALL_BUFF = 1,
	VISION_MODE_BIG_BUFF = 2
} Work_Mode_e;

typedef enum
{
	BULLET_SPEED_NONE = 0,
	BIG_AMU_10 = 10,
	SMALL_AMU_15 = 15,
	BIG_AMU_16 = 16,
	SMALL_AMU_18 = 18,
	SMALL_AMU_30 = 30,
} Bullet_Speed_e;

typedef struct
{
	Enemy_Color_e enemy_color;
	Work_Mode_e work_mode;
	Bullet_Speed_e bullet_speed;

	float yaw;
	float pitch;
	float roll;
} Vision_Send_s;

typedef struct
{
    // X向前/Y向左/Z向上;姿态角为度,gyro为rad/s,里程航向为rad。
    // 时间戳为底盘采集快照的时间,IMU为该时刻最近一次完整采样。
    uint32_t timestamp_ms;
    float accel[3];
    float gyro[3];
    float roll;
    float pitch;
    float yaw;
    float left_wheel_distance_mm;
    float right_wheel_distance_mm;
    float left_wheel_speed_mm_s;
    float right_wheel_speed_mm_s;
    float x_mm;
    float y_mm;
    float yaw_rad;
    float vx_mm_s;
    float wz_rad_s;
    uint8_t robot_state;
    uint8_t chassis_mode;
    uint8_t online_flags;
    uint8_t claw_mode;
} Rescue_Telemetry_s;

typedef struct
{
    float vx_mm_s;
    float vy_mm_s;
    float wz_rad_s;
    uint8_t chassis_mode;
    uint8_t claw_mode;
    uint8_t camera_pitch_deg; // 解码后统一为角度；旧 0x0201 的末字节先按档位映射。
} Rescue_Control_s;
#pragma pack()

_Static_assert(sizeof(float) == 4U, "rescue protocol requires binary32 floats");
_Static_assert(sizeof(Rescue_Telemetry_s) == 80U, "update telemetry wire format");
_Static_assert(sizeof(Rescue_Control_s) == 15U, "update control wire format");
_Static_assert(offsetof(Rescue_Control_s, camera_pitch_deg) == 14U, "update camera field offset");

/**
 * @brief 调用此函数初始化和视觉的串口通信
 *
 * @param handle 用于和视觉通信的串口handle(C板上一般为USART1,丝印为USART2,4pin)
 */
Vision_Recv_s *VisionInit(UART_HandleTypeDef *_handle);
void RescueControlInit(UART_HandleTypeDef *_handle);

/**
 * @brief 发送视觉数据
 *
 */
void VisionSend();

/**
 * @brief 设置视觉发送标志位
 *
 * @param enemy_color
 * @param work_mode
 * @param bullet_speed
 */
void VisionSetFlag(Enemy_Color_e enemy_color, Work_Mode_e work_mode, Bullet_Speed_e bullet_speed);

/**
 * @brief 设置发送数据的姿态部分
 *
 * @param yaw
 * @param pitch
 */
void VisionSetAltitude(float yaw, float pitch, float roll);

uint8_t RescueSendFrame(uint16_t cmd_id, uint8_t flags, const void *payload, uint16_t payload_len);
uint8_t RescueGetControl(Rescue_Control_s *control, uint8_t *received);
uint8_t RescueControlIsOnline(void);

#endif // !MASTER_PROCESS_H
