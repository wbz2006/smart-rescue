# 上位机—下位机通信协议

本协议使用 Seasky 帧校验方式。USART10 保持原有 115200 双向控制/遥测；USART7 使用 921600 8N1，RX接收相同格式的控制帧，TX保留为调试文本。上位机每 10 ms 发送一帧完整控制命令，下位机仅在 USART10 每 10 ms 发送遥测。

## 串口参数

- USART10：PE2 为 RX、PE3 为 TX，115200 baud，8 data bits，no parity，1 stop bit，无硬件流控
- USART7：PE7 为 RX、PE8 为 TX，921600 baud，8 data bits，no parity，1 stop bit，无硬件流控
- 帧内多字节整数和浮点数均为 little-endian；浮点数为 IEEE-754 binary32

## 帧格式

| 字段 | 长度 | 说明 |
| --- | ---: | --- |
| SOF | 1 byte | 固定 `0xA5` |
| LEN | 2 bytes | 后续数据区长度，即 `SEQ + FLAGS + PAYLOAD` 字节数 |
| CRC8 | 1 byte | 对 SOF 和 LEN（字节 0–2）计算 |
| CMD | 2 bytes | 命令 ID |
| SEQ | 1 byte | 发送端每成功发出一帧加一，按 8 bit 回绕 |
| FLAGS | 1 byte | 当前保留，发送为 `0` |
| PAYLOAD | LEN − 2 bytes | 命令数据 |
| CRC16 | 2 bytes | 对帧头至 PAYLOAD 计算，低字节先发 |

帧总长度为 `LEN + 8`。当前最大 PAYLOAD 为 128 bytes。CRC 算法沿用项目的 `crc_8`（初值 `0x00`）与 `crc_16`（初值 `0xFFFF`、多项式 `0xA001`）。

## 命令与 payload

所有字段按表格顺序紧密排列，不含 C 结构体对齐填充。时间戳为 MCU `HAL_GetTick()` 毫秒计数，按 `uint32` 回绕。

| 方向 | CMD | 名称 | 频率 | payload |
| --- | ---: | --- | ---: | --- |
| 下位机 → 上位机 | USART10 `0x0101` | 完整遥测 | 100 Hz | `Rescue_Telemetry_s`，共 80 bytes |
| 上位机 → 下位机 | USART10/USART7 `0x0201` | 完整控制，兼容旧相机档位 | 100 Hz | `<fffBBB`，共 15 bytes |
| 上位机 → 下位机 | USART10/USART7 `0x0202` | 完整控制，相机角度直发 | 100 Hz | `Rescue_Control_s` / `<fffBBB`，共 15 bytes |

`Rescue_Telemetry_s` 字段顺序为：`timestamp_ms:uint32`；`accel[3]:float` (m/s²)、`gyro[3]:float` (rad/s)、`roll/pitch/yaw:float` (degree)；`left_wheel_distance_mm`、`right_wheel_distance_mm` (mm)、`left_wheel_speed_mm_s`、`right_wheel_speed_mm_s` (mm/s)；`x_mm`、`y_mm` (mm)、`yaw_rad` (rad)、`vx_mm_s` (mm/s)、`wz_rad_s` (rad/s)；`robot_state`、`chassis_mode`、`online_flags`、`claw_mode:uint8`。该帧完整长度为 90 bytes，100 Hz 时上行约 9000 bytes/s，占 115200 baud、8N1 上行容量约 78%。

两种下行控制帧的字段布局相同，仅末字节的解释随 CMD 改变：

| payload 偏移 | 字段 | 类型 | 说明 |
| ---: | --- | --- | --- |
| 0 | `vx_mm_s` | float32 | 前进速度，mm/s |
| 4 | `vy_mm_s` | float32 | 差速底盘上位机固定发送 0 |
| 8 | `wz_rad_s` | float32 | 角速度，rad/s |
| 12 | `chassis_mode` | uint8 | `0=CHASSIS_ZERO_FORCE`、`1=CHASSIS_MOVE` |
| 13 | `claw_mode` | uint8 | 沿用既有模式校验；上位机正常任务与调角时发送 `1` 或 `2` |
| 14 | `camera_pos`（`0x0201`）/ `camera_pitch_deg`（`0x0202`） | uint8 | 旧档位或整数舵机目标角 |

Python 打包格式均为 `<fffBBB`，payload 为 15 bytes，`LEN=17`，完整帧为 25 bytes。串口为全双工，上下行分别计算带宽。`Rescue_Control_s` 的大小与末字段偏移有编译期断言；接收旧帧后，固件先把档位映射成角度，再保存到统一的 `camera_pitch_deg` 字段。

- `0x0201`：末字节只能为 `0` 或 `1`，分别映射到高位 `110°` 和低位 `45°`。高位按本次确认从 `90°` 更新为 `110°`，低位沿用当前仓库的 `45°`，不采用参考方案中的 `0°`。
- `0x0202`：末字节为整数度，`110` 表示 `110°`。协议值域为 `0..180`，本机实际允许范围为 **`45..110°`（包含边界）**，对应 `application/robot_def.h` 中的 `CAMERA_PITCH_MIN_DEG=45`、`CAMERA_PITCH_MAX_DEG=110`。旧档位映射后的角度也经过同一行程校验；旧协议低位和遥控器低位预置仍为 `45°`。
- 角度零点和正方向沿用 `ServoSetAngle()`，不代表镜头相对水平面的实测俯仰角。启动及遥控器高位均为 `110°`。

IMU 三轴顺序与项目 `attitude_t` 中的 XYZ 顺序相同；加速度和角速度是 BMI088/INS 当前输出值。欧拉角来自 INS 解算，单位为度。

遥测帧时间戳表示本次快照的打包时间。左右轮距离是从下位机启动起累计的里程，直行前进为正，重启后归零。左右轮速度单位为 mm/s，前进为正。里程计位置初始为零，`x` 初始朝向为正方向，`y` 向底盘右侧为正；`yaw_rad` 逆时针为正。

控制量中 `vx` 前进为正、`vy` 向底盘右侧为正、`wz` 逆时针为正。`chassis_mode`：`0=CHASSIS_ZERO_FORCE`、`1=CHASSIS_MOVE`；`claw_mode`：`0=CLAW_ZERO_POS`、`1=CLAW_LOCK`、`2=CLAW_RELEASE`。固件保留原有 `claw_mode=0..2` 接收语义，上位机按联调方案仅下发 `1/2`。下位机会拒绝未知命令、长度不符、CRC 失败、非有限浮点数、无效模式值、无效旧档位或越界角度的控制帧；整帧拒收时不修改上次有效控制快照、不更新在线时间，也不刷新 daemon。

`online_flags`：bit 0 表示近 200 ms 内收到有效上位机控制帧；bit 1 表示遥控器在线（仅在编译启用遥控器模式时使用）。

遥测末字节 `claw_mode` 回传固件当前持有的套筒模式：`0=CLAW_ZERO_POS`、`1=CLAW_LOCK`、`2=CLAW_RELEASE`。它来自控制状态，不是位置传感器反馈；该值表示当前目标模式，不能据此确认套筒机构已物理到位。

## 控制源与超时

`application/robot_def.h` 默认启用 `AUTO_CONTROL`。USART7 和 USART10 分别维护最近一次有效控制及其超时；两路同时在线时 USART7 优先，USART7 超过 200 ms 无有效帧时回退到在线的 USART10。两路均超过 200 ms 无有效帧时，下位机将底盘切换到 `CHASSIS_ZERO_FORCE`，夹爪切换到 `CLAW_RELEASE`，摄像头保持最后有效目标角度；上电尚未收到有效控制帧时，夹爪保持 `CLAW_ZERO_POS`，摄像头保持 `110°`。USART7 只接收控制、不发送协议遥测，TX用于串口调试文本。需要用遥控器调试时，关闭 `AUTO_CONTROL` 并启用 `REMOTE_CONTROL`；左开关上/中对应摄像头 `110°/45°`，下档或遥控掉线保持原目标。

## 上位机应用映射与接口边界

- ROS `linear.x` 以 m/s 表示，映射到 `vx_mm_s` 时乘以 1000；差速底盘的 `vy_mm_s` 固定发送 0。`angular.z` 以 rad/s 表示，直接映射到 `wz_rad_s`，不做缩放或取反。
- `vx_mm_s` 与 `wz_rad_s` 可同时非零，差速底盘据此执行弧线运动；下位机不做速度/旋转互斥或优先级改写。
- 控制帧是每 10 ms 发送一次的完整状态快照。串口打开或重连后发送零速度 `CHASSIS_MOVE`；松开按键时保持该模式，由底盘速度斜坡减速。断开连接时发送 `CHASSIS_ZERO_FORCE`。
- `claw_mode`、旧 `camera_pos` 和新 `camera_pitch_deg` 都是持续目标；重复帧保持目标，不代表每帧重启一次舵机动作。相机仅在目标角度发生变化时更新 PWM。
- 当前协议定义 `0x0201`、`0x0202` 控制帧与 `0x0101` 遥测帧，没有握手、单独 ACK 或安全区到达命令，也没有相机角度反馈。`robot_state` 沿用固件现有机器人工作状态；遥测 `claw_mode` 只表示当前套筒目标模式，不表示舵机或套筒物理到位。
- 物理落框/抬框与 `claw_mode` 枚举的对应关系、舵机稳定时间及 `camera_pos` 的物理含义，需按机构实测确认；在这些定义补齐前，不将模式值或现有状态解释成动作完成反馈。

上位机任务层负责视觉过期停车与安全区判定。它应持续接收并校验遥测；有效遥测和 `online_flags.bit0` 只反映链路/控制帧在线，不是动作完成确认。

## 帧长度示例

- 完整遥测：`LEN=82`，完整帧 90 bytes。
- 控制命令（`0x0201` / `0x0202`）：`LEN=17`，完整帧 25 bytes。

以下两帧均为零速度、`chassis_mode=0`、`claw_mode=1`、`SEQ=0`、`FLAGS=0`。第二帧保留联调方案的编解码对拍数据；其 `37°` 低于本机机械下限 `45°`，固件会整帧拒收。

```text
旧帧：camera_pos=0，映射为 110°
A5 11 00 59 01 02 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 01 00 0B 3A

新帧：camera_pitch_deg=37
A5 11 00 59 02 02 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 01 25 8E A5
```

本机机械下限（低位预置）和高位示例，其他字段与上例相同：

```text
新帧：camera_pitch_deg=45，机械下限和低位预置
A5 11 00 59 02 02 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 01 2D 8F 63

新帧：camera_pitch_deg=110，高位
A5 11 00 59 02 02 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 01 6E CE 92
```

## 实现位置

- `seasky_protocol.c/.h`：通用帧打包和校验
- `master_process.c/.h`：USART10 收发、USART7 控制接收及优先级仲裁
- `robot_cmd.c`：统一遥测快照、下行控制接入与发送周期
- `host_controller/`：WASD 控制程序及 Windows exe 构建脚本
- `chassis.c`：左右轮里程计反馈
- `ins_task.c/.h`：惯导数据读取接口
