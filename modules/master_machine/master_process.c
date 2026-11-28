/**
 * @file master_process.c
 * @author neozng
 * @brief  module for recv&send vision data
 * @version beta
 * @date 2022-11-03
 * @todo 增加对串口调试助手协议的支持,包括vofa和serial debug
 * @copyright Copyright (c) 2022
 *
 */
#include "master_process.h"
#include "seasky_protocol.h"
#include "daemon.h"
#include "bsp_log.h"
#include "robot_def.h"
#include <math.h>
#include <string.h>

static USARTInstance *vision_usart_instance;

static Vision_Recv_s recv_data;
static Vision_Send_s send_data;
static DaemonInstance *vision_daemon_instance;
static uint8_t rescue_tx_seq;

void VisionSetFlag(Enemy_Color_e enemy_color, Work_Mode_e work_mode, Bullet_Speed_e bullet_speed)
{
    send_data.enemy_color = enemy_color;
    send_data.work_mode = work_mode;
    send_data.bullet_speed = bullet_speed;
}

void VisionSetAltitude(float yaw, float pitch, float roll)
{
    send_data.yaw = yaw;
    send_data.pitch = pitch;
    send_data.roll = roll;
}

/**
 * @brief 离线回调函数,将在daemon.c中被daemon task调用
 * @attention 由于HAL库的设计问题,串口开启DMA接收之后同时发送有概率出现__HAL_LOCK()导致的死锁,使得无法
 *            进入接收中断.通过daemon判断数据更新,重新调用服务启动函数以解决此问题.
 *
 * @param id vision_usart_instance的地址,此处没用.
 */
static void VisionOfflineCallback(void *id)
{
#ifdef VISION_USE_UART
    USARTServiceInit(vision_usart_instance);
#endif // !VISION_USE_UART
    LOGWARNING("[vision] vision offline, restart communication.");
}

#ifdef VISION_USE_UART

#include "bsp_usart.h"

#define RESCUE_RX_ACCUM_SIZE (RESCUE_RECV_SIZE * 2U)
typedef struct
{
    USARTInstance *usart_instance;
    uint8_t rx_accum[RESCUE_RX_ACCUM_SIZE];
    uint16_t rx_accum_len;
    Rescue_Control_s control;
    uint32_t control_tick;
    uint8_t control_received;
} Rescue_Control_Channel_s;

static Rescue_Control_Channel_s rescue_uart10_channel;
static Rescue_Control_Channel_s rescue_uart7_channel;

static uint8_t DecodeRescueControl(const Rescue_Frame_s *frame, Rescue_Control_s *candidate)
{
    if ((frame->cmd_id != RESCUE_CMD_DOWN_CONTROL &&
         frame->cmd_id != RESCUE_CMD_DOWN_CONTROL_PITCH) ||
        frame->payload_len != sizeof(*candidate))
        return 0U;

    memcpy(candidate, frame->payload, sizeof(*candidate));
    if (!isfinite(candidate->vx_mm_s) || !isfinite(candidate->vy_mm_s) ||
        !isfinite(candidate->wz_rad_s) || candidate->chassis_mode > CHASSIS_MOVE ||
        candidate->claw_mode > CLAW_RELEASE)
        return 0U;

    if (frame->cmd_id == RESCUE_CMD_DOWN_CONTROL)
    {
        if (candidate->camera_pitch_deg > CAMERA_LOAD)
            return 0U;
        candidate->camera_pitch_deg = candidate->camera_pitch_deg == CAMERA_LOAD
                                          ? CAMERA_LOAD_ANGLE
                                          : CAMERA_ZERO_ANGLE;
    }
    if (candidate->camera_pitch_deg > 180U ||
        candidate->camera_pitch_deg < CAMERA_PITCH_MIN_DEG ||
        candidate->camera_pitch_deg > CAMERA_PITCH_MAX_DEG)
        return 0U;

    return 1U;
}

static void DecodeRescueBuffer(Rescue_Control_Channel_s *channel)
{
    uint16_t offset = 0U;

    while (offset < channel->rx_accum_len)
    {
        while (offset < channel->rx_accum_len && channel->rx_accum[offset] != PROTOCOL_CMD_ID)
            ++offset;
        if (channel->rx_accum_len - offset < 6U)
            break;

        uint16_t cmd_id = (uint16_t)channel->rx_accum[offset + 4U] |
                          ((uint16_t)channel->rx_accum[offset + 5U] << 8);
        if (cmd_id != RESCUE_CMD_DOWN_CONTROL &&
            cmd_id != RESCUE_CMD_DOWN_CONTROL_PITCH)
        {
            ++offset;
            continue;
        }

        uint16_t frame_len = RescueProtocolFrameLength(channel->rx_accum + offset);
        // 两种控制帧均为固定长度，坏 LEN 不能阻塞后续有效帧。
        if (frame_len != RESCUE_PROTOCOL_HEADER_SIZE + sizeof(Rescue_Control_s) +
                             RESCUE_PROTOCOL_TAIL_SIZE)
        {
            ++offset;
            continue;
        }
        if (channel->rx_accum_len - offset < frame_len)
            break;

        Rescue_Frame_s frame;
        if (RescueProtocolUnpack(channel->rx_accum + offset, frame_len, &frame))
        {
            Rescue_Control_s candidate;
            if (DecodeRescueControl(&frame, &candidate))
            {
                channel->control = candidate;
                channel->control_tick = HAL_GetTick();
                channel->control_received = 1U;
                if (channel == &rescue_uart10_channel)
                    DaemonReload(vision_daemon_instance);
            }
            offset = (uint16_t)(offset + frame_len);
            continue;
        }
        ++offset;
    }

    if (offset != 0U)
    {
        channel->rx_accum_len = (uint16_t)(channel->rx_accum_len - offset);
        if (channel->rx_accum_len != 0U)
            memmove(channel->rx_accum, channel->rx_accum + offset, channel->rx_accum_len);
    }
}



/**
 * @brief 接收解包回调函数,将在bsp_usart.c中被usart rx callback调用
 * @todo  1.提高可读性,将get_protocol_info的第四个参数增加一个float类型buffer
 *        2.添加标志位解码
 */
static void DecodeRescueChannel(Rescue_Control_Channel_s *channel)
{
    uint16_t recv_len = channel->usart_instance->recv_len;
    if (recv_len > RESCUE_RX_ACCUM_SIZE)
        return;
    if (recv_len > RESCUE_RX_ACCUM_SIZE - channel->rx_accum_len)
        channel->rx_accum_len = 0U;
    memcpy(channel->rx_accum + channel->rx_accum_len,
           channel->usart_instance->recv_buff, recv_len);
    channel->rx_accum_len = (uint16_t)(channel->rx_accum_len + recv_len);
    DecodeRescueBuffer(channel);
}

static void DecodeVision()
{
    DecodeRescueChannel(&rescue_uart10_channel);
}

static void DecodeDebugControl()
{
    DecodeRescueChannel(&rescue_uart7_channel);
}

Vision_Recv_s *VisionInit(UART_HandleTypeDef *_handle)
{
    USART_Init_Config_s conf;
    conf.module_callback = DecodeVision;
    conf.recv_buff_size = RESCUE_RECV_SIZE;
    conf.usart_handle = _handle;
    vision_usart_instance = USARTRegister(&conf);
    rescue_uart10_channel.usart_instance = vision_usart_instance;

    // 为master process注册daemon,用于判断视觉通信是否离线
    Daemon_Init_Config_s daemon_conf = {
        .callback = VisionOfflineCallback, // 离线时调用的回调函数,会重启串口接收
        .owner_id = vision_usart_instance,
        .reload_count = 20,
    };
    vision_daemon_instance = DaemonRegister(&daemon_conf);

    return &recv_data;
}

void RescueControlInit(UART_HandleTypeDef *_handle)
{
    USART_Init_Config_s conf;
    conf.module_callback = DecodeDebugControl;
    conf.recv_buff_size = 1U;
    conf.usart_handle = _handle;
    rescue_uart7_channel.usart_instance = USARTRegisterIT(&conf);
}

/**
 * @brief 发送函数
 *
 * @param send 待发送数据
 *
 */
void VisionSend()
{
    // buff和txlen必须为static,才能保证在函数退出后不被释放,使得DMA正确完成发送
    // 析构后的陷阱需要特别注意!
    static uint16_t flag_register;
    static uint8_t send_buff[VISION_SEND_SIZE];
    static uint16_t tx_len;
    // TODO: code to set flag_register
    flag_register = 30 << 8 | 0b00000001;
    // 将数据转化为seasky协议的数据包
    get_protocol_send_data(0x02, flag_register, &send_data.yaw, 3, send_buff, &tx_len);
    USARTSend(vision_usart_instance, send_buff, tx_len, USART_TRANSFER_DMA);
}

#endif // VISION_USE_UART

uint8_t RescueSendFrame(uint16_t cmd_id, uint8_t flags, const void *payload, uint16_t payload_len)
{
#ifdef VISION_USE_UART
    static uint8_t send_buff[RESCUE_SEND_SIZE];
    uint16_t tx_len;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (vision_usart_instance == NULL || !USARTIsReady(vision_usart_instance))
    {
        __set_PRIMASK(primask);
        return 0U;
    }

    tx_len = RescueProtocolPack(cmd_id, rescue_tx_seq, flags, payload, payload_len,
                                send_buff, sizeof(send_buff));
    if (tx_len == 0U)
    {
        __set_PRIMASK(primask);
        return 0U;
    }

    if (USARTSend(vision_usart_instance, send_buff, tx_len, USART_TRANSFER_DMA) != HAL_OK)
    {
        __set_PRIMASK(primask);
        return 0U;
    }
    ++rescue_tx_seq;
    __set_PRIMASK(primask);
    return 1U;
#else
    UNUSED(cmd_id);
    UNUSED(flags);
    UNUSED(payload);
    UNUSED(payload_len);
    return 0U;
#endif
}

static uint8_t RescueControlRead(Rescue_Control_s *control, uint8_t *received)
{
    uint8_t online = 0U;
    uint32_t primask;

    primask = __get_PRIMASK();
    __disable_irq();
#ifdef VISION_USE_UART
    const uint32_t now = HAL_GetTick();
    const uint8_t uart7_online = rescue_uart7_channel.control_received &&
                                 (uint32_t)(now - rescue_uart7_channel.control_tick) <=
                                     RESCUE_CONTROL_TIMEOUT_MS;
    const uint8_t uart10_online = rescue_uart10_channel.control_received &&
                                  (uint32_t)(now - rescue_uart10_channel.control_tick) <=
                                      RESCUE_CONTROL_TIMEOUT_MS;
    if (uart7_online || (!uart10_online && rescue_uart7_channel.control_received))
    {
        if (control != NULL)
            *control = rescue_uart7_channel.control;
        online = uart7_online;
    }
    else if (rescue_uart10_channel.control_received)
    {
        if (control != NULL)
            *control = rescue_uart10_channel.control;
        online = uart10_online;
    }
    else if (control != NULL)
        memset(control, 0, sizeof(*control));
    if (received != NULL)
        *received = (uint8_t)(rescue_uart7_channel.control_received ||
                              rescue_uart10_channel.control_received);
#else
    if (control != NULL)
        memset(control, 0, sizeof(*control));
    if (received != NULL)
        *received = 0U;
#endif
    __set_PRIMASK(primask);
    return online;
}

uint8_t RescueGetControl(Rescue_Control_s *control, uint8_t *received)
{
    if (control == NULL)
        return 0U;

    return RescueControlRead(control, received);
}

uint8_t RescueControlIsOnline(void)
{
    return RescueControlRead(NULL, NULL);
}

#ifdef VISION_USE_VCP

#include "bsp_usb.h"
static uint8_t *vis_recv_buff;

static void DecodeVision(uint16_t recv_len)
{
    uint16_t flag_register;
    get_protocol_info(vis_recv_buff, &flag_register, (uint8_t *)&recv_data.pitch);
    // TODO: code to resolve flag_register;
}

/* 视觉通信初始化 */
Vision_Recv_s *VisionInit(UART_HandleTypeDef *_handle)
{
    UNUSED(_handle); // 仅为了消除警告
    USB_Init_Config_s conf = {.rx_cbk = DecodeVision};
    vis_recv_buff = USBInit(conf);

    // 为master process注册daemon,用于判断视觉通信是否离线
    Daemon_Init_Config_s daemon_conf = {
        .callback = VisionOfflineCallback, // 离线时调用的回调函数,会重启串口接收
        .owner_id = NULL,
        .reload_count = 5, // 50ms
    };
    vision_daemon_instance = DaemonRegister(&daemon_conf);

    return &recv_data;
}

void VisionSend()
{
    static uint16_t flag_register;
    static uint8_t send_buff[VISION_SEND_SIZE];
    static uint16_t tx_len;
    // TODO: code to set flag_register
    flag_register = 30 << 8 | 0b00000001;
    // 将数据转化为seasky协议的数据包
    get_protocol_send_data(0x02, flag_register, &send_data.yaw, 3, send_buff, &tx_len);
    USBTransmit(send_buff, tx_len);
}

#endif // VISION_USE_VCP
