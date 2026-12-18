/**
 * @file    app_vision.c
 * @brief   视觉消息有效性实现：路线更新、灯色时效、心跳在线判断。
 * @owner   电控B
 */

#include "app_vision.h"
#include "app_line_task.h"
#include "app_config.h"
#include "vision_protocol.h"
#include "main.h"           /* HAL_GetTick */
#include "bsp_uart.h"      /* 舵机指令直通 */

/** 最近有效路线，0 表示尚未收到 */
static uint8_t s_route;

/** 当前有效灯色（0 = 无有效值） */
static uint8_t s_light;
static uint8_t s_green_count;
static uint32_t s_green_tick;

/** 灯色最近一次更新时间 */
static uint32_t s_light_tick;

/** 心跳最近一次收到时间 */
static uint32_t s_heartbeat_tick;

/** 视觉在线：1 = 心跳新鲜 */
static uint8_t s_vision_ok;

/** 相机正常：心跳里的 state.bit0 */
static uint8_t s_camera_ok;

/** 帧率字段有效：心跳里的 state.bit1 */
static uint8_t s_fps_valid;

/** 视觉软件主版本：心跳里的 state.bit2..4（V2 = 2） */
static uint8_t s_software_version;

/** 灯色有效期（ms）：取帧里的 ttl 字段，单位 50 ms */
static uint16_t s_light_ttl_ms;

/** seq 诊断用：上一帧序号 / 是否已建立基准 */
static uint8_t s_last_seq;
static uint8_t s_have_seq;

/**
 * @brief 业务帧的 seq 连续性诊断
 * @param seq 本帧序号
 * @return 无
 * @note  只打日志，不影响功能；视觉重启由 App_Vision_Update 里的在线跳变处理
 */
/** 丢帧日志限速（5 秒一条） */
static uint32_t s_seq_log_tick;

static void App_Vision_CheckSeq(uint8_t seq)
{
    uint8_t expected;

    if (s_have_seq != 0U)
    {
        expected = (uint8_t)(s_last_seq + 1U);
        if (seq != expected)
        {
            /* 丢帧诊断限速：灯色帧 20 Hz，逐帧打会把串口塞满、白占 CPU。
             * 5 秒最多一条。 */
            if ((HAL_GetTick() - s_seq_log_tick) >= 5000U)
            {
                s_seq_log_tick = HAL_GetTick();
                LOG("vision seq jump: expect %u got %u\r\n", expected, seq);
            }
        }
    }

    s_last_seq = seq;
    s_have_seq = 1U;
}

/**
 * @brief 处理选路帧（0x10）
 * @param frame 帧数据
 * @return 无
 * @note  保留最近有效数字，分叉处由循迹任务锁定路线。
 */
static void App_Vision_HandleRoute(const VisionFrame_t *frame)
{
    if (frame->vision_route < 1U || frame->vision_route > 3U ||
        frame->vision_conf < VISION_CONF_MIN || frame->vision_route == s_route)
    {
        return;
    }

    s_route = frame->vision_route;

    LOG("vision route updated -> %u (conf=%u)\r\n", s_route, frame->vision_conf);
}

/**
 * @brief 处理灯色帧（0x11）
 * @param frame 帧数据
 * @param now   当前 tick
 * @return 无
 * @note  conf 不足视为"没看见"，不做更新；有效则刷新灯色与时间戳
 */
static void App_Vision_HandleLight(const VisionFrame_t *frame, uint32_t now)
{
    const uint8_t stop_light = frame->vision_light == VISION_LIGHT_RED ||
                               frame->vision_light == VISION_LIGHT_YELLOW;
    const uint8_t min_conf = stop_light ? VISION_STOP_LIGHT_CONF_MIN : VISION_CONF_MIN;
    // 只按新收到的灯色帧累计，不能反复读取同一个缓存绿灯放行。
    if (frame->vision_light == VISION_LIGHT_GREEN && frame->vision_conf >= min_conf) {
        if (now - s_green_tick > VISION_MSG_TTL_MS) s_green_count = 0U;
        s_green_tick = now;
        if (s_green_count < VISION_GREEN_CONFIRM_FRAMES) ++s_green_count;
        if (s_green_count < VISION_GREEN_CONFIRM_FRAMES) return;
    } else {
        s_green_count = 0U;
        if (s_light == VISION_LIGHT_GREEN) s_light = VISION_LIGHT_UNKNOWN;
    }
    if (frame->vision_conf < min_conf)
    {
        return;
    }

    /* 只在灯色跳变时打一行：0x11 是 20 Hz，逐帧打会把串口塞满 */
    if (s_light != frame->vision_light)
    {
        LOG("vision light -> %u (conf=%u)\r\n",
            (unsigned int)frame->vision_light, (unsigned int)frame->vision_conf);
    }

    s_light = frame->vision_light;
    s_light_tick = now;
    if (stop_light)
        App_Line_Task_RecordLight(now, s_light, frame->vision_conf);

    /* 有效期跟着视觉走：ttl 单位 50 ms；没填（0）时退回默认值 */
    s_light_ttl_ms = (uint16_t)((uint16_t)frame->vision_ttl_50ms * 50U);
    if (s_light_ttl_ms == 0U)
    {
        s_light_ttl_ms = VISION_MSG_TTL_MS;
    }
}

/**
 * @brief 处理心跳帧（0x12）
 * @param frame 帧数据
 * @param now   当前 tick
 * @return 无
 * @note  心跳 1 Hz，不逐帧打印（日志阻塞约 7 ms，会占满串口）；
 *        只在"视觉上线/离线""相机有图/掉线"这几个跳变点打一次。
 */
static void App_Vision_HandleHeartbeat(const VisionFrame_t *frame, uint32_t now)
{
    uint8_t camera;

    s_heartbeat_tick = now;

    camera = (uint8_t)(((frame->vision_state & VISION_STATE_ONLINE) != 0U) ? 1U : 0U);
    s_fps_valid = (uint8_t)(((frame->vision_state & VISION_STATE_FPS_VALID) != 0U) ? 1U : 0U);
    s_software_version = (uint8_t)((frame->vision_state & VISION_STATE_VERSION_MASK)
                                   >> VISION_STATE_VERSION_SHIFT);

    if (s_vision_ok == 0U)
    {
        s_vision_ok = 1U;
        s_camera_ok = camera;

        Vision_ResetSeqExpectation();
        s_have_seq = 0U;

        LOG("vision online (camera=%u fps=%u fps_ok=%u ver=%u)\r\n",
            s_camera_ok, frame->vision_fps, s_fps_valid, s_software_version);
        return;
    }

    if (camera != s_camera_ok)
    {
        s_camera_ok = camera;
        LOG("camera %s\r\n", (camera != 0U) ? "ok" : "lost");
    }
}

/**
 * @brief 更新在线状态与灯色时效
 * @param now 当前 tick
 * @return 无
 * @note  离线只在"在线 -> 离线"跳变时打印一次；上电时本来就是离线，不会误报
 */
static void App_Vision_CheckTimeouts(uint32_t now)
{
    if (s_vision_ok != 0U)
    {
        if ((now - s_heartbeat_tick) > VISION_HB_TIMEOUT_MS)
        {
            s_vision_ok = 0U;
            s_camera_ok = 0U;
            LOG("vision offline\r\n");
        }
    }

    /* 灯色时效：过期即视为没看见 */
    if (s_light != 0U)
    {
        if ((now - s_light_tick) > (uint32_t)s_light_ttl_ms)
        {
            s_light = 0U;
        }
    }
}

void App_Vision_Init(void)
{
    VisionFrame_t frame;

    s_route = 0U;
    s_light = 0U;
    s_light_tick = 0U;
    s_green_count = 0U;
    s_green_tick = 0U;
    s_heartbeat_tick = 0U;
    s_vision_ok = 0U;
    s_camera_ok = 0U;
    s_last_seq = 0U;
    s_have_seq = 0U;

    Vision_Init();

    /* 清掉上电时缓冲里可能残留的字节 */
    while (Vision_GetFrame(&frame) != 0U)
    {
    }
}

#if (APP_SERIAL_CMD_ENABLE != 0)

/**
 * @brief 视觉口收到的 "@#xxx!" 直接转发给舵机总线（调试用）
 * @note  视觉帧的帧头不是 '@'（0x40），所以不会和正常视觉数据冲突。
 *        用法：串口助手往视觉口发 "@#000PID002!"，主控转发 "#000PID002!" 给舵机。
 */
static void App_Vision_ForwardServoCommand(void)
{
    char buffer[32];
    uint8_t length;
    uint8_t ch;

    while (BSP_Uart_GetAvailableDataSize(BSP_UART_VISION) > 0U)
    {
        uint8_t head = BSP_Uart_ReadByte(BSP_UART_VISION, 0U);

        if (head != (uint8_t)'@')
        {
            /* 视觉帧头：交给后面的视觉解析器 */
            if (head == (uint8_t)APP_FRAME_HEAD0)
            {
                return;
            }

            /* 其它杂字节（如发送新行留下的 CR LF）直接丢弃，避免堵住缓冲区 */
            BSP_Uart_AddReadIndex(BSP_UART_VISION, 1U);
            continue;
        }

        BSP_Uart_AddReadIndex(BSP_UART_VISION, 1U);   /* 吃掉 '@' */

        length = 0U;
        while ((BSP_Uart_GetAvailableDataSize(BSP_UART_VISION) > 0U) &&
               (length < (uint8_t)(sizeof(buffer) - 1U)))
        {
            ch = BSP_Uart_ReadByte(BSP_UART_VISION, 0U);
            BSP_Uart_AddReadIndex(BSP_UART_VISION, 1U);
            buffer[length] = (char)ch;
            length++;

            if (ch == '!')
            {
                break;
            }
        }

        buffer[length] = '\0';

        /* 只转发以 '!' 结尾的完整指令 */
        if ((length >= 2U) && (buffer[length - 1U] == '!'))
        {
            BSP_Uart_SendData(BSP_UART_SERVO, (const uint8_t *)buffer, length);
            LOG("[servo] %s\r\n", buffer);
        }
    }
}

#endif /* APP_SERIAL_CMD_ENABLE */

void App_Vision_Update(void)
{
    /* 先处理舵机指令直通，再走正常视觉解析 */
#if (APP_SERIAL_CMD_ENABLE != 0)
    App_Vision_ForwardServoCommand();
#endif

    VisionFrame_t frame;
    uint32_t now;

    now = HAL_GetTick();

    while (Vision_GetFrame(&frame) != 0U)
    {
        if (frame.vision_type == APP_FRAME_TYPE_VISION_ROUTE)
        {
            App_Vision_CheckSeq(frame.vision_seq);
            App_Vision_HandleRoute(&frame);
        }
        else if (frame.vision_type == APP_FRAME_TYPE_VISION_LIGHT)
        {
            App_Vision_CheckSeq(frame.vision_seq);
            App_Vision_HandleLight(&frame, now);
        }
        else if (frame.vision_type == APP_FRAME_TYPE_VISION_HB)
        {
            App_Vision_HandleHeartbeat(&frame, now);
        }
    }

    App_Vision_CheckTimeouts(now);
}

uint8_t App_Vision_GetRoute(void)
{
    return s_route;
}

void App_Vision_ClearLight(void)
{
    s_light = VISION_LIGHT_UNKNOWN;
    s_light_tick = 0U;
    s_green_count = 0U;
    s_green_tick = 0U;
}

uint8_t App_Vision_GetLight(void)
{
    return s_light;
}

uint8_t App_Vision_IsOk(void)
{
    return s_vision_ok;
}

uint8_t App_Vision_IsCameraOk(void)
{
    return s_camera_ok;
}
