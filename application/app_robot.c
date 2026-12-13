/**
 * @file    app_robot.c
 * @brief   整机状态实现：帧值驱动的模式/档位状态 + 模式进入退出动作。
 * @owner   电控B
 */

#include "app_robot.h"
#include "app_auto_arm.h"
#include "app_config.h"
#include "app_arm.h"
#include "app_chassis.h"    /* 安全态出口：停车 */
#include "app_line_task.h"
#include "bsp_log.h"

/** 当前模式（APP_MODE_*_V） */
static uint8_t s_mode;

/** 当前放置高度档索引 */
static uint8_t s_slot;

/** 当前载荷状态（LOAD_*_V） */

/**
 * @brief 请求所有执行器进入安全状态
 * @param  无
 * @return 无
 * @note   底盘：取消自动任务并停车；机构：停在当前位置，剩余段不再下发
 * @note   切模式、链路丢失、急停都走这一个出口，避免多处写停车逻辑
 */
static void App_Robot_RequestSafeState(void)
{
    App_Chassis_RequestStop();
    App_Arm_Stop();
}

/**
 * @brief 进入某个模式时执行的动作
 * @param mode 目标模式
 * @return 无
 */
static void App_Robot_EnterMode(uint8_t mode)
{
    switch (mode)
    {
        case APP_MODE_INIT_V:
            /* 初始态：不写任何执行器目标，保持安全 */
            break;

        case APP_MODE_COMP_AUTO_V:
            // 自动路线选择和循迹阶段由统一任务链管理。
            App_Line_Task_Init();
            App_Auto_Arm_Reset();
            App_Arm_AutoInit();         // 摆到伸臂态，夹具保持不动
            break;

        case APP_MODE_COMP_MANUAL_V:
            /* 手动阶段：摇杆输入立即生效 */
            break;

        case APP_MODE_ARM_DEBUG_V:
            /* 底盘禁行由 freertos.c 的 drive_ok 模式白名单强制；
               动作键只在 COMP_MANUAL / ARM_DEBUG 生效，见 app_remote.c */
            break;

        case APP_MODE_CHASSIS_DEBUG_V:
            /* 机构动作由 app_remote.c 的 HandleArmKeys 门控挡住；
               本模式只允许动底盘 */
            break;

        default:
            break;
    }

    LOG("mode -> %s (slot=%u)\r\n",
        App_Robot_GetModeName(mode), s_slot);
}

/**
 * @brief 离开某个模式时执行的动作
 * @param mode 即将离开的模式
 * @return 无
 * @note  目前所有模式共用"请求安全态"；将来某模式有专属退出动作时再加 case
 */
static void App_Robot_ExitMode(uint8_t mode)
{
    if (mode == APP_MODE_COMP_AUTO_V)
    {
        App_Line_Task_Init();
    }

    App_Robot_RequestSafeState();
}

void App_Robot_Init(void)
{
    s_mode    = APP_MODE_INIT_V;
    s_slot   = 0U;
}

void App_Robot_Update(void)
{
    switch (s_mode)
    {
        case APP_MODE_COMP_AUTO_V:
            break;

        case APP_MODE_COMP_MANUAL_V:
            /* 手动阶段由按键事件驱动，暂不需要周期处理 */
            break;

        case APP_MODE_ARM_DEBUG_V:
            /* 与比赛手动相同：右杆手轮 + 单控键 + 动作键，只是底盘被 drive_ok 禁掉 */
            break;

        case APP_MODE_CHASSIS_DEBUG_V:
            /* 底盘调试由电控A 侧处理 */
            break;

        default:
            break;
    }
}

void App_Robot_ApplyMode(uint8_t mode)
{
    if (mode == s_mode)
    {
        return;
    }

    App_Robot_ExitMode(s_mode);
    s_mode = mode;
    App_Robot_EnterMode(s_mode);
}

void App_Robot_OnLinkLost(void)
{
#if (CHASSIS_LINE_TEST_STANDALONE != 0)
    // 独立试车允许没有遥控器；其他模式仍沿用失联安全停车。
    if (s_mode == APP_MODE_COMP_AUTO_V) return;
#endif
    if (s_mode == APP_MODE_INIT_V)
    {
        return;
    }

    App_Robot_ExitMode(s_mode);
    s_mode = APP_MODE_INIT_V;

    LOG("link lost -> INIT\r\n");
}

uint8_t App_Robot_GetMode(void)
{
    return s_mode;
}

void App_Robot_SetSlot(uint8_t slot)
{
    /* 越界一律落到 0 号槽位，避免脏数据选到不存在的表 */
    s_slot = (slot < ARM_SLOT_AMOUNT) ? slot : 0U;
}

uint8_t App_Robot_GetSlot(void)
{
    return s_slot;
}

const char *App_Robot_GetModeName(uint8_t mode)
{
    switch (mode)
    {
        case APP_MODE_INIT_V:            return "INIT";
        case APP_MODE_COMP_AUTO_V:       return "COMP_AUTO";
        case APP_MODE_COMP_MANUAL_V:     return "COMP_MANUAL";
        case APP_MODE_ARM_DEBUG_V:       return "ARM_DEBUG";
        case APP_MODE_CHASSIS_DEBUG_V:   return "CHASSIS_DEBUG";
        default:                         return "UNKNOWN";
    }
}
