/**
 * @file    app_auto_arm.c
 * @brief   机械臂自动阶段编排实现。
 */

#include "app_auto_arm.h"

#include "app_config.h"
#include "app_arm.h"
#include "app_line_task.h"
#include "bsp_log.h"

/** 放置是否已经下发（每次进入自动模式复位） */
static uint8_t s_place_done;

void App_Auto_Arm_Reset(void)
{
    s_place_done = 0U;
}

void App_Auto_Arm_Update(uint8_t auto_active)
{
    if (auto_active == 0U)
    {
        return;                     /* 不在自动模式 */
    }

    if (s_place_done != 0U)
    {
        return;                     /* 已经放置过，不再重复 */
    }

    if (App_Arm_IsBusy() != 0U)
    {
        return;                     /* 手上动作没跑完，先不插队 */
    }

    /* 循迹完成才放置；失败(stage 3)不放置 */
    if (line_merge_trial.stage != LINE_FLOW_STAGE_DONE)
    {
        return;
    }

    /* 到终点后底盘要先后退一点，退完再放（否则机械臂一动 drive_ok=0，车动不了） */
    if (App_Line_Task_Backing() != 0U)
    {
        return;
    }

    s_place_done = 1U;
    App_Arm_AutoPlace();
    LOG("auto arm: 循迹完成，执行放置\r\n");
}


