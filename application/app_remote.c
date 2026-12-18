/**
 * @file    app_remote.c
 * @brief   遥控处理实现：读帧、应用状态、摇杆/按键处理、链路超时判断。
 * @owner   电控B
 */

#include "app_remote.h"
#include "app_config.h"
#include "app_robot.h"
#include "remote_protocol.h"
#include "app_arm.h"
#include "main.h"          /* HAL_GetTick */

/** 前后目标量（-100~100，+ 为前） */
static int8_t s_vx;

/** 软件急停锁存：1 = 锁存中，期间忽略帧里的 mode 与全部操作 */


/** 右杆上下：默认管高度，单控时管选中的关节 */
static int8_t s_vx2;

/** 右杆左右：默认管夹爪 */
static int8_t s_vy2;

/** 平移目标量（-100~100，+ 为左） */
static int8_t s_vy;

/** 旋转目标量（-100~100，+ 为左旋） */
static int8_t s_wz;

/** 精细/修正档：1 = 精细（原样映射），0 = 修正（小偏差吸附） */
static uint8_t s_fine_mode;

/** 链路状态：1 = 正常 */
static uint8_t s_link_ok;

/** 最近一次收到有效帧的 tick */
static uint32_t s_last_rx_tick;

/** 本轮延迟是否已打过警告（避免每 10 ms 刷一条） */
static uint8_t s_have_warned;

/** 上一次的按键状态，用于边沿检测 */
static uint8_t s_prev_btn_low;
static uint8_t s_prev_btn_high;

/**
 * @brief 求绝对值
 * @param value 输入值
 * @return 绝对值
 */
static int8_t App_Remote_Abs(int8_t value)
{
    return (value < 0) ? (int8_t)(-value) : value;
}

/**
 * @brief 停止运动：清掉所有目标量
 * @param  无
 * @return 无
 * @note   链路超时、急停、模式退出都调用它，避免多处重复清目标
 */
static void App_Remote_StopMotion(void)
{
    s_vx = 0;
    s_vy = 0;
    s_vx2 = 0;
    s_vy2 = 0;
    s_wz = 0;
}

/**
 * @brief 摇杆死区处理
 * @param raw 原始值（-100~100）
 * @return 死区内返回 0，否则返回原值
 * @note   精细/修正档都不改变摇杆比例，只影响是否吸附方向
 */
static int8_t App_Remote_ApplyDeadzone(int8_t raw)
{
    if ((raw > -RC_JOY_DEADZONE) && (raw < RC_JOY_DEADZONE))
    {
        return 0;
    }

    return raw;
}

/**
 * @brief 处理摇杆：死区 + 修正档"小偏差吸附"
 * @param vx_raw 原始前后值
 * @param vy_raw 原始平移值
 * @return 无
 * @note  精细档：摇杆原样映射（任意方向）；
 *        修正档：主轴取绝对值大的那个，另一轴偏差 <= RC_SNAP_RANGE_PCT 时清零（吸附到纯前后/纯左右）；
 *                偏差大于该值说明是有意斜推，保留原方向。
 */
static void App_Remote_ApplyStick(int8_t vx_raw, int8_t vy_raw)
{
    int8_t vx = App_Remote_ApplyDeadzone(vx_raw);
    int8_t vy = App_Remote_ApplyDeadzone(vy_raw);

    if (s_fine_mode == 0U)
    {
        if (App_Remote_Abs(vx) >= App_Remote_Abs(vy))
        {
            if (App_Remote_Abs(vy) <= RC_SNAP_RANGE_PCT)
            {
                vy = 0;
            }
        }
        else
        {
            if (App_Remote_Abs(vx) <= RC_SNAP_RANGE_PCT)
            {
                vx = 0;
            }
        }
    }

    s_vx = vx;
    /* 2026-12-11：换 2.0 手柄后左右又反了一回，说明 2.0 手柄的 vy 方向
     * 本身是对的（符合"vy+ = 车体左侧"），之前给 1.0 手柄加的取反要去掉。 */
    s_vy = vy;
}

/**
 * @brief 处理旋转键（按住生效，松开为 0）
 * @param btn_low 低 8 键位图
 * @return 无
 */
static void App_Remote_ApplyRotate(uint8_t btn_low)
{
    /* 旋转方向：实测"左旋/右旋"与车体实际相反，按实际给（电控A 2026-12-08）
     *   左 → +wz
     *   右 → -wz */
    if ((btn_low & RC_BTN_ROT_FAST_LEFT) != 0U)
    {
        s_wz = (int8_t)RC_ROT_FAST_PCT;
    }
    else if ((btn_low & RC_BTN_ROT_FAST_RIGHT) != 0U)
    {
        s_wz = (int8_t)(-RC_ROT_FAST_PCT);
    }
    else if ((btn_low & RC_BTN_ROT_SLOW_LEFT) != 0U)
    {
        s_wz = (int8_t)RC_ROT_SLOW_PCT;
    }
    else if ((btn_low & RC_BTN_ROT_SLOW_RIGHT) != 0U)
    {
        s_wz = (int8_t)(-RC_ROT_SLOW_PCT);
    }
    else
    {
        s_wz = 0;
    }
}

/**
 * @brief 处理精细/修正切换键（按下沿生效）
 * @param pressed 本帧新按下的高 8 键位图
 * @return 无
 */
static void App_Remote_HandleFineKey(uint8_t pressed)
{
    if ((pressed & RC_BTN_FINE_MODE) == 0U)
    {
        return;
    }

    s_fine_mode = (s_fine_mode == 0U) ? 1U : 0U;

    LOG("fine mode -> %s\r\n", (s_fine_mode != 0U) ? "FINE" : "SNAP");
}


/**
 * @brief 处理功能键：单控选择 / 选槽位 / 快速松爪（按下沿触发一次）
 * @param pressed 本帧新按下的高 8 键位图
 * @return 无
 * @note  比赛手动与机械臂调试都响应；调试模式只是把底盘禁掉
 */
static void App_Remote_HandleFunctionKeys(uint8_t pressed)
{
    if ((App_Robot_GetMode() != APP_MODE_COMP_MANUAL_V) &&
        (App_Robot_GetMode() != APP_MODE_ARM_DEBUG_V))
    {
        return;
    }

    if ((pressed & RC_BTN_SLOT_NEXT) != 0U)
    {
        /* 只切槽位，不动作；按完再按 btn_low 的槽位键才会移过去 */
        App_Arm_SelectNextSlot();
    }

    if ((pressed & RC_BTN_GRIP_OPEN) != 0U)
    {
        App_Arm_Set_Action(ARM_ACT_GRIP_OPEN);
    }

    if ((pressed & RC_BTN_SINGLE_J1) != 0U)
    {
        App_Arm_SelectSingleJoint(ARM_JOINT_BASE);
    }

    if ((pressed & RC_BTN_SINGLE_J2) != 0U)
    {
        App_Arm_SelectSingleJoint(ARM_JOINT_ARM1);
    }

    if ((pressed & RC_BTN_SINGLE_J3) != 0U)
    {
        App_Arm_SelectSingleJoint(ARM_JOINT_ARM2);
    }

    if ((pressed & RC_BTN_SINGLE_EXIT) != 0U)
    {
        App_Arm_ClearSingleJoint();
    }
}

/**
 * @brief 处理机械臂动作键（按下沿触发一次）
 * @param pressed 本帧新按下的低 8 键位图
 * @return 无
 * @note   只在比赛手动和机械臂调试下响应，其余模式一律不动
 */
static void App_Remote_HandleArmKeys(uint8_t pressed)
{
    uint8_t mode = App_Robot_GetMode();

    if ((mode != APP_MODE_COMP_MANUAL_V) && (mode != APP_MODE_ARM_DEBUG_V))
    {
        return;
    }

    if ((pressed & RC_BTN_ARM_PREPARE) != 0U)
    {
        App_Arm_Set_Action(ARM_ACT_PREPARE);
    }

    if ((pressed & RC_BTN_ARM_STOW) != 0U)
    {
        App_Arm_Set_Action(ARM_ACT_STOW);
    }

    if ((pressed & RC_BTN_ARM_SAFE) != 0U)
    {
        App_Arm_Set_Action(ARM_ACT_SAFE);
    }

    if ((pressed & RC_BTN_ARM_SLOT) != 0U)
    {
        App_Arm_Set_Action(ARM_ACT_SLOT);       /* 只负责移到当前槽位，选槽位见 bit6 */
    }
}

/**
 * @brief 处理一帧遥控数据
 * @param data 解析结果
 * @return 无
 */
static void App_Remote_HandleFrame(const RemoteData_t *data)
{
    uint8_t pressed_low;
    uint8_t pressed_high;

    /* 急停：按下沿只卸力（机械臂 PDST），不改模式、不锁存。
     * 模式下按键/微调照常可用，人可以用手把臂摆到安全位后继续。 */
    if (((data->btn_high & RC_BTN_ESTOP) != 0U) &&
        ((s_prev_btn_high & RC_BTN_ESTOP) == 0U))
    {
        App_Remote_StopMotion();
        App_Arm_Release();
        LOG("ESTOP: 卸力（模式保持）\r\n");
    }

    /* 状态字段：直接应用（值不变也无害） */
    App_Robot_ApplyMode(data->mode);
    App_Robot_SetSlot(data->slot);
    /* 摇杆与旋转 */
    App_Remote_ApplyStick(data->vx, data->vy);
    /* 右杆也要过死区：手轮没有死区时，回中的零点残余会被累加器积分，
     * 每 0.33 秒就推出 1 个脉冲，臂会"没人动却自己慢慢塌下来"。 */
    s_vx2 = App_Remote_ApplyDeadzone(data->vx2);   /* 右杆上下 */
    s_vy2 = App_Remote_ApplyDeadzone(data->vy2);   /* 右杆左右 */
    App_Remote_ApplyRotate(data->btn_low);

    /* 按键边沿：本帧按下且上一帧没按 */
    pressed_low = (uint8_t)(data->btn_low & (uint8_t)(~s_prev_btn_low));
    pressed_high = (uint8_t)(data->btn_high & (uint8_t)(~s_prev_btn_high));

    App_Remote_HandleFineKey(pressed_high);
    App_Remote_HandleFunctionKeys(pressed_high);

    App_Remote_HandleArmKeys(pressed_low);

    s_prev_btn_low = data->btn_low;
    s_prev_btn_high = data->btn_high;
}

/**
 * @brief 链路超时判断
 * @param  无
 * @return 无
 * @note  超过 RC_RX_WARN_MS 打一次警告；超过 RC_RX_LOST_MS 判丢失、停车并回初始模式
 */
static void App_Remote_CheckLink(void)
{
    uint32_t elapsed;

    if (s_link_ok == 0U)
    {
        return;
    }

    elapsed = HAL_GetTick() - s_last_rx_tick;

    if (elapsed > RC_RX_LOST_MS)
    {
        s_link_ok = 0U;
        App_Remote_StopMotion();
        App_Robot_OnLinkLost();
        LOG("remote link lost (%lu ms)\r\n", (unsigned long)elapsed);
    }
    else if ((elapsed > RC_RX_WARN_MS) && (s_have_warned == 0U))
    {
        s_have_warned = 1U;
        LOG("remote frame late (%lu ms)\r\n", (unsigned long)elapsed);
    }
}

void App_Remote_Init(void)
{
    RemoteData_t data;

    s_vx = 0;
    s_vy = 0;
    s_wz = 0;
    s_fine_mode = 0U;
    s_link_ok = 1U;
    s_last_rx_tick = HAL_GetTick();
    s_have_warned = 0U;
    s_prev_btn_low = 0U;
    s_prev_btn_high = 0U;

    Remote_Init();

    /* 清掉上电时缓冲里可能残留的字节，避免把旧帧当有效数据 */
    while (Remote_GetFrame(&data) != 0U)
    {
    }
}

void App_Remote_Update(void)
{
    RemoteData_t data;

    while (Remote_GetFrame(&data) != 0U)
    {
        s_last_rx_tick = HAL_GetTick();
        s_link_ok = 1U;
        s_have_warned = 0U;

        App_Remote_HandleFrame(&data);
    }

    App_Remote_CheckLink();

    /* 手轮：比赛手动 + 机械臂调试都能用（调试模式只是把底盘禁掉） */
    if ((App_Robot_GetMode() == APP_MODE_COMP_MANUAL_V) ||
        (App_Robot_GetMode() == APP_MODE_ARM_DEBUG_V))
    {
        App_Arm_Stick_Update(s_vx2, s_vy2, s_fine_mode);
    }
}

int8_t App_Remote_GetVx2(void)
{
    return s_vx2;
}

int8_t App_Remote_GetVy2(void)
{
    return s_vy2;
}

int8_t App_Remote_GetVx(void)
{
    return s_vx;
}

int8_t App_Remote_GetVy(void)
{
    return s_vy;
}

int8_t App_Remote_GetWz(void)
{
    return s_wz;
}

uint8_t App_Remote_IsFineMode(void)
{
    return s_fine_mode;
}

uint8_t App_Remote_IsLinkOk(void)
{
    return s_link_ok;
}
