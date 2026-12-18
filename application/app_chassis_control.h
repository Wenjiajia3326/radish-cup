#ifndef APP_CHASSIS_CONTROL_H
#define APP_CHASSIS_CONTROL_H

#include "app_chassis.h"

// 本拍的控制结果，由底盘状态机决定是否进入故障。
typedef enum
{
    CHASSIS_CONTROL_NO_OUTPUT = 0,  // 等待首拍、禁用或其他原因，本拍无驱动输出。
    CHASSIS_CONTROL_OK,             // 已算出本拍四轮输出。
    CHASSIS_CONTROL_ENCODER_ERROR   // 允许运动时测速异常，已清零输出。
} ChassisControlResult;

// 编码器累计转角快照：弧度，逆时针为正；序号随有效采样增加。
// 仅供同一底盘任务读取；不是IMU角度，打滑会产生误差。
typedef struct
{
    float radians;
    uint32_t sequence;
    uint8_t valid;
} ChassisYaw;
ChassisYaw Chassis_Control_GetYaw(void);
void Chassis_Control_Init(void);
void Chassis_Control_SetTarget(ChassisSpeed target);
// 本地试车覆盖旋转斜坡；传0、0恢复配置默认值，不改变平移斜坡。
void Chassis_Control_SetAngularRamp(float accel, float decel);
// 手动平移斜坡覆盖；传0恢复默认配置。
void Chassis_Control_SetLinearRamp(float accel, float decel);
// 设置横移目标归零时的减速度；传0恢复默认配置，单位m/s²。
void Chassis_Control_SetLateralDecel(float decel);
ChassisControlResult Chassis_Control_Update(const ChassisConfig *config,
                                            const ChassisEncoder *encoder,
                                            uint8_t enabled, float dt_s,
                                            ChassisOutput *output);

// 调用者先确认本拍控制成功，再检查斜坡是否归零、四轮是否低于或等于停稳阈值。
uint8_t Chassis_Control_IsStopped(float max_wheel_speed);

// 重置本段行程计数，在新路线或新阶段开始时调用。
void Chassis_Control_ResetOdometry(void);
// 返回本段累计前进距离（m）：只统计车体系 vx > 0 的分量，原地旋转和后退不计入。
float Chassis_Control_GetOdometry(void);
// 返回最近一次提交的整车速度目标快照，仅供调试记录使用。
ChassisSpeed Chassis_Control_GetTarget(void);

// 同一底盘任务在控制更新后读取，不修改反馈消费资格。
typedef struct {
    ChassisSpeed target, ramp;
    WheelSpeed wheel_target, wheel_feedback;
} ChassisTelemetry;
ChassisTelemetry Chassis_Control_GetTelemetry(void);

#endif
