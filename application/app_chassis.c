// 底盘运动控制：管理受控停车、编码器反馈和硬件输出。
#include "app_chassis.h"
#include "app_chassis_io.h"
#include "app_chassis_control.h"
#include <stddef.h>
#include "app_config.h"
#include <math.h>
static float chassis_stop_time = 0.0f;  // 连续满足停稳条件的累计时间，单位秒；条件中断就清零。

// 当前底盘状态，由本模块管理，其他模块通过查询函数读取。
static ChassisStatus chassis_status = CHASSIS_STATUS_NOT_READY;

// 底盘控制配置：具体参数来自app_config.h。
// 计数范围由后续硬件初始化流程填写，目前0表示尚未准备好。
static ChassisConfig chassis_config =
{
    .ramp =
    {
        .linear_accel = CHASSIS_LINEAR_ACCEL,
        .linear_decel = CHASSIS_LINEAR_DECEL,
        .angular_accel = CHASSIS_ANGULAR_ACCEL,
        .angular_decel = CHASSIS_ANGULAR_DECEL
    },

    .mecanum =
    {
        .wheel_radius = CHASSIS_WHEEL_RADIUS_M,
        .half_length = CHASSIS_HALF_LENGTH_M,
        .half_width = CHASSIS_HALF_WIDTH_M
    },

    .max_wheel_speed = CHASSIS_MAX_WHEEL_SPEED_RAD_S,
    .count_range = 0U,
    .counts_per_rev = CHASSIS_COUNTS_PER_REV
};
ChassisStatus App_Chassis_GetStatus(void)
{
    return chassis_status;
}
void App_Chassis_Init(void)
{
    // 软件状态被重新初始化后，须重新完成启动流程。
    chassis_status = CHASSIS_STATUS_NOT_READY;

    chassis_stop_time = 0.0f;

    Chassis_Control_Init();
}

uint8_t App_Chassis_SetTarget(const ChassisSpeed *target)
{
    // 空闲状态可接收手动目标。
    if (chassis_status != CHASSIS_STATUS_IDLE &&
        chassis_status != CHASSIS_STATUS_DONE)
    {
        return 0;
    }

    if (target == NULL)
    {
        return 0;
    }

    // 拒绝NaN和无穷值，避免无效目标进入斜坡和PI计算。
    if (!isfinite(target->vx) ||
        !isfinite(target->vy) ||
        !isfinite(target->wz))
    {
        return 0;
    }

    // 复制三个速度值，不保存调用者的指针。
    Chassis_Control_SetTarget(*target);
    return 1;
}
void App_Chassis_RequestStop(void)
{
    chassis_stop_time = 0.0f;
    Chassis_Control_SetTarget((ChassisSpeed){0});
    if (chassis_status != CHASSIS_STATUS_FAULT &&
        chassis_status != CHASSIS_STATUS_NOT_READY &&
        chassis_status != CHASSIS_STATUS_STOPPING)
    {
        chassis_status = CHASSIS_STATUS_STOPPING;
    }
}
uint8_t App_Chassis_Update(const ChassisConfig *config,
                           const ChassisEncoder *encoder,
                           uint8_t enabled,
                           float dt_s,
                           ChassisOutput *output)
{
    ChassisControlResult result = Chassis_Control_Update(config, encoder,
                                                       enabled, dt_s, output);
    if (result == CHASSIS_CONTROL_ENCODER_ERROR)
    {
        chassis_status = CHASSIS_STATUS_FAULT;
    }
    return result == CHASSIS_CONTROL_OK;
}

uint8_t App_Chassis_Control(const ChassisConfig *config,
                           const ChassisMotorMap *map,
                           uint8_t enabled,
                           float dt_s)
{
    ChassisEncoder encoder;
    ChassisOutput output = {0};
    uint8_t control_valid;

    // 读取失败时传NULL，通知测速逻辑取消旧计数起点。
    if (App_Chassis_Read_Encoder(map, &encoder) == 0)
    {
        control_valid = App_Chassis_Update(
            config, NULL, enabled, dt_s, &output);
    }
    else
    {
        control_valid = App_Chassis_Update(
            config, &encoder, enabled, dt_s, &output);
    }

    // 即使禁止运行或计算失败，也要执行Update给出的零输出。
    if (App_Chassis_Write_Output(map, &output) == 0)
    {
        if (chassis_status != CHASSIS_STATUS_NOT_READY)
        {
            chassis_status = CHASSIS_STATUS_FAULT;
        }
        App_Chassis_Stop(&output);

        // 轮位映射可能出错，直接按电路板接口尝试全部归零。
        Chassis_IO_TryZeroAll();

        return 0;
    }

    return control_valid;
}
uint8_t App_Chassis_Init_Hardware(void)
{
    uint8_t output_ready;
    uint8_t encoder_ready;

    // 清除旧范围，获取成功后再填入有效值。
    chassis_config.count_range = 0U;

    // 配置不符合当前测速要求时，不继续启动硬件。
    if (BSP_Motor_Get_Encoder_Range(
            &chassis_config.count_range) == 0)
    {
        return 0;
    }

    // PWM从零输出启动。
    output_ready = BSP_Motor_Output_Init();

    // 启动编码器，之后才能周期读取计数。
    encoder_ready = BSP_Motor_Encoder_Init();

    return output_ready && encoder_ready;
}
// 启动前集中检查固定配置，周期控制不重复检查这些固定数值。
// 编码器计数范围稍后从BSP获取；循迹参数留到自动任务入口检查。
static uint8_t App_Chassis_Check_Config(void)
{
    // 几何尺寸必须为有限正数，单位为米。
    if (!isfinite(chassis_config.mecanum.wheel_radius) ||
        !isfinite(chassis_config.mecanum.half_length) ||
        !isfinite(chassis_config.mecanum.half_width) ||
        chassis_config.mecanum.wheel_radius <= 0.0f ||
        chassis_config.mecanum.half_length <= 0.0f ||
        chassis_config.mecanum.half_width <= 0.0f)
    {
        return 0;
    }

    // 斜坡和轮速上限不能使用尚未确认的零值。
    if (!isfinite(chassis_config.ramp.linear_accel) ||
        !isfinite(chassis_config.ramp.linear_decel) ||
        !isfinite(chassis_config.ramp.angular_accel) ||
        !isfinite(chassis_config.ramp.angular_decel) ||
        !isfinite(chassis_config.max_wheel_speed) ||
        chassis_config.ramp.linear_accel <= 0.0f ||
        chassis_config.ramp.linear_decel <= 0.0f ||
        chassis_config.ramp.angular_accel <= 0.0f ||
        chassis_config.ramp.angular_decel <= 0.0f ||
        chassis_config.max_wheel_speed <= 0.0f ||
        chassis_config.counts_per_rev == 0U)
    {
        return 0;
    }

    // 增益允许为0；PI的大小关系由Pid_Init检查，此处只补充有限值及驱动范围。
    if (!isfinite(CHASSIS_SPEED_KP) ||
        !isfinite(CHASSIS_SPEED_KI) ||
        !isfinite(CHASSIS_SPEED_INTEGRAL_MAX) ||
        !isfinite(CHASSIS_SPEED_OUTPUT_MIN) ||
        !isfinite(CHASSIS_SPEED_OUTPUT_MAX) ||
        CHASSIS_SPEED_OUTPUT_MIN < -1000.0f ||
        CHASSIS_SPEED_OUTPUT_MIN > 0.0f ||
        CHASSIS_SPEED_OUTPUT_MAX < 0.0f ||
        CHASSIS_SPEED_OUTPUT_MAX > 1000.0f)
    {
        return 0;
    }

    // 硬件正向补偿必须有效，硬件范围必须包含零且不超过BSP千分比能力。
    if (!isfinite(CHASSIS_POSITIVE_DUTY_SCALE) ||
        CHASSIS_POSITIVE_DUTY_SCALE <= 0.0f ||
        !isfinite(CHASSIS_HARDWARE_DUTY_MIN) ||
        !isfinite(CHASSIS_HARDWARE_DUTY_MAX) ||
        CHASSIS_HARDWARE_DUTY_MIN < -1000.0f ||
        CHASSIS_HARDWARE_DUTY_MIN >= 0.0f ||
        CHASSIS_HARDWARE_DUTY_MAX <= 0.0f ||
        CHASSIS_HARDWARE_DUTY_MAX > 1000.0f)
    {
        return 0;
    }

    return 1;
}
uint8_t App_Chassis_Start(void)
{
    // 清除旧目标、测速历史和PI状态。
    App_Chassis_Init();

    // 检查底盘配置。
    if (App_Chassis_Check_Config() == 0)
    {
        return 0;
    }

    // 配置四轮PI，各轮积分独立。
    if (App_Chassis_Init_PI(
            CHASSIS_SPEED_KP,
            CHASSIS_SPEED_KI,
            CHASSIS_SPEED_INTEGRAL_MAX,
            CHASSIS_SPEED_OUTPUT_MIN,
            CHASSIS_SPEED_OUTPUT_MAX) == 0)
    {
        return 0;
    }

    // 启动PWM和编码器。
    if (App_Chassis_Init_Hardware() == 0)
    {
        App_Chassis_Init();
        return 0;
    }

    // 配置、PI和硬件均已准备成功，目前没有自动任务占用。
    chassis_status = CHASSIS_STATUS_IDLE;

    return 1;
}
// 本周期控制完成后检查停稳。
static void App_Chassis_Update_Stop(float dt_s, uint8_t control_valid)
{
    if (control_valid == 0U || CHASSIS_STOP_CONFIRM_S <= 0.0f)
    {
        chassis_stop_time = 0.0f;
        return;
    }
    if (Chassis_Control_IsStopped(CHASSIS_STOP_WHEEL_RPS) == 0U)
    {
        chassis_stop_time = 0.0f;
        return;
    }
    chassis_stop_time += dt_s;
    if (chassis_stop_time >= CHASSIS_STOP_CONFIRM_S)
    {
        chassis_status = CHASSIS_STATUS_IDLE;
    }
}

// 周期总入口：执行编码器采样、斜坡、运动学解算、四轮控制和硬件输出。
uint8_t App_Chassis_Run(const ChassisMotorMap *map,
                       uint8_t enabled, float dt_s)
{
    uint8_t motion_allowed = enabled;
    uint8_t control_valid;

    if (enabled == 0U)
    {
        App_Chassis_RequestStop();
        if (chassis_status != CHASSIS_STATUS_FAULT &&
            chassis_status != CHASSIS_STATUS_NOT_READY)
        {
            chassis_status = CHASSIS_STATUS_IDLE;
        }
    }
    else if (!isfinite(dt_s) || dt_s <= 0.0f)
    {
        chassis_status = CHASSIS_STATUS_FAULT;
    }
    else if (chassis_status == CHASSIS_STATUS_STOPPING)
    {
        Chassis_Control_SetTarget((ChassisSpeed){0});
    }
    if (chassis_status == CHASSIS_STATUS_FAULT ||
        chassis_status == CHASSIS_STATUS_NOT_READY)
    {
        Chassis_Control_SetTarget((ChassisSpeed){0});
        motion_allowed = 0U;
    }
    control_valid = App_Chassis_Control(&chassis_config, map,
                                        motion_allowed, dt_s);
    if (chassis_status == CHASSIS_STATUS_STOPPING)
    {
        App_Chassis_Update_Stop(dt_s, control_valid);
    }
    return control_valid;
}
