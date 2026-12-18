// 声明底盘目标接收接口。
#ifndef APP_CHASSIS_H
#define APP_CHASSIS_H

#include <stdint.h>
#include "mecanum.h"
#include "motor.h"
#include "bsp_motor.h"


/// @brief 底盘对外报告的运行状态。
typedef enum
{
    CHASSIS_STATUS_NOT_READY = 0, ///< 尚未准备好，不接受运动请求。
    CHASSIS_STATUS_IDLE,          ///< 没有自动任务，可按许可接收手动目标。
    CHASSIS_STATUS_RUNNING,       ///< 自动任务执行中，包括短时丢线找回。
    CHASSIS_STATUS_WAITING,       ///< 自动任务暂停等待，保留任务进度。
    CHASSIS_STATUS_STOPPING,      ///< 正在减速结束或取消任务。
    CHASSIS_STATUS_DONE,          ///< 自动任务正常完成，保留完成结果。
    CHASSIS_STATUS_FAULT          ///< 出现故障，拒绝运动请求。
} ChassisStatus;
/// @brief 读取底盘当前运行状态。
/// @return 当前状态，取值见ChassisStatus。
/// @note 由同一RobotTask顺序调用；不修改状态，不操作硬件。
ChassisStatus App_Chassis_GetStatus(void);
/// @brief 底盘目标变化的加减速限制。
typedef struct
{
    float linear_accel;   ///< 前后、横移加速度限制，单位m/s²，必须大于0。
    float linear_decel;   ///< 前后、横移减速度限制，单位m/s²，必须大于0。
    float angular_accel;  ///< 旋转角加速度限制，单位rad/s²，必须大于0。
    float angular_decel;  ///< 旋转角减速度限制，单位rad/s²，必须大于0。
} ChassisRampConfig;
/// @brief 同一次测速采样取得的四轮编码器计数。
typedef struct
{
    uint16_t front_left;   ///< 左前轮计数。
    uint16_t front_right;  ///< 右前轮计数。
    uint16_t rear_left;    ///< 左后轮计数。
    uint16_t rear_right;   ///< 右后轮计数。
} ChassisEncoder;
/// @brief 四个轮位对应的电路板电机接口。
typedef struct
{
    BSPMotorId front_left;   ///< 左前轮连接的电机接口。
    BSPMotorId front_right;  ///< 右前轮连接的电机接口。
    BSPMotorId rear_left;    ///< 左后轮连接的电机接口。
    BSPMotorId rear_right;   ///< 右后轮连接的电机接口。
} ChassisMotorMap;
/// @brief 四轮驱动请求，单位为驱动千分比，正方向与轮速目标一致。
typedef struct
{
    float front_left;
    float front_right;
    float rear_left;
    float rear_right;

} ChassisOutput;
/// @brief 一次底盘控制更新所需的配置。
typedef struct
{
    ChassisRampConfig ramp;    ///< 前后、横移和旋转的加减速限制。
    MecanumConfig mecanum;     ///< 轮半径和前后、左右轮中心距离的一半。
    float max_wheel_speed;    ///< 四轮角速度绝对值上限，单位rad/s。
    uint32_t count_range;     ///< 编码器计数范围，即ARR加1。
    uint32_t counts_per_rev;  ///< 轮子转一圈的最终计数，已计入必要的倍频与减速比。
} ChassisConfig;

/// @brief 将最终目标和平滑目标清零。
/// @note 开始接收目标前调用；不操作硬件，不代表电机已停止。
void App_Chassis_Init(void);

/// @brief 保存底盘速度目标。
/// @param target 车身速度；vx、vy单位m/s，wz单位rad/s。
/// @return 接收成功返回1；非IDLE/DONE状态、空指针或非有限速度返回0，原目标不变。
/// @note 仅IDLE或DONE状态接收手动目标；被拒绝的目标不缓存，恢复后须重新提交。
/// @note 正方向沿用ChassisSpeed定义；本接口接收实际速度，不接收百分比。
///       复制目标内容，不保留传入指针；当前仅支持同一主循环顺序调用。
///       本函数不执行限速、控制计算或硬件输出。
uint8_t App_Chassis_SetTarget(const ChassisSpeed *target);

/// @brief 更新一次底盘平滑速度目标。
/// @param config 加减速限制，只读；函数不保留此指针。
/// @param dt_s 距上次更新经过的时间，单位s，必须大于0。
/// @return 成功返回1；参数无效返回0，平滑目标不变。
/// @note 所有输入数值必须有限；先调用初始化函数。
///       当前仅支持同一主循环顺序调用，不操作硬件。
///       前后与横移分别限制变化率，不限制合成平移加速度。
uint8_t App_Chassis_Update_Ramp(const ChassisRampConfig *config,
                               float dt_s);
/// @brief 将当前平滑目标解算为四轮目标，并统一限速。
/// @param config 底盘几何配置，只读；尺寸单位m，不保留指针。
/// @param max_speed 四轮角速度绝对值上限，单位rad/s，必须大于0。
/// @return 成功返回1；参数无效返回0，原四轮目标不变。
/// @note 所有输入数值必须有限；先初始化，再更新斜坡。
///       当前仅支持同一主循环顺序调用，不操作硬件。
uint8_t App_Chassis_Update_Wheel(const MecanumConfig *config,
                                float max_speed);

/// @brief 根据四轮当前计数更新实际轮速。
/// @param encoder 本次四轮计数，只读，不保留指针；NULL表示本次采样失败。
/// @param count_range 四轮共同的计数范围，即ARR加1，支持2～65536。
/// @param counts_per_rev 四轮共同的每轮一圈最终计数，已计入必要的倍频与减速比。
/// @param dt_s 两次采样间隔，单位s，必须大于0且有限。
/// @return 四轮均有效返回VALID；正常建立起点返回READY；任一异常返回ERROR。
///         必须明确比较枚举值，不能用非零判断反馈是否有效。
/// @note 先调用App_Chassis_Init；本接口仅用于四轮计数配置相同的情况。
///       失败时有效标志置0，保留旧轮速，旧值不可当成本次反馈使用。
///       固定周期顺序调用；漏采样时以NULL通知本函数，重新建立起点。
///       更改计数配置前须重新初始化；每次真实计数变化须小于计数范围的一半。
///       本接口按app_config中的编码器符号统一反馈，推动车身前进为正；调用者不要再次反号。
///       仅由同一主循环顺序调用；不操作硬件，也不自动检测反馈超时。
MotorSampleResult App_Chassis_Update_Feedback(const ChassisEncoder *encoder,
                                   uint32_t count_range,
                                   uint32_t counts_per_rev,
                                   float dt_s);

/// @brief 用同一组参数初始化四轮PI，四轮积分分别保存。
/// @param kp 比例系数，必须大于等于0；输入采用rad/s，输出采用驱动千分比。
/// @param ki 积分系数，必须大于等于0；与上述单位及秒制积分匹配。
/// @param integral_max 积分输出绝对值上限，单位为驱动千分比，必须大于0。
/// @param output_min 驱动请求下限，单位为驱动千分比，必须小于output_max。
/// @param output_max 驱动请求上限，单位为驱动千分比，须与后续BSP允许范围一致。
/// @return 四轮全部初始化成功返回1，否则返回0并禁止PI计算。
/// @note 所有参数必须有限；先调用App_Chassis_Init。
///       输出范围还会与方向补偿反算出的各轮范围取交集；当前左轮[-500,600]、右轮[-600,500]。
///       仅在停止控制计算时配置，成功配置会清空四轮积分。
///       本函数不操作硬件，不自动停止电机；调用者须先确保停止输出。
uint8_t App_Chassis_Init_PI(float kp,
                           float ki,
                           float integral_max,
                           float output_min,
                           float output_max);

/// @brief 根据四轮目标与反馈，计算一次四轮PI驱动请求。
/// @param dt_s 本次控制间隔，单位s，必须大于0且有限。
/// @param output 接收四轮驱动请求，不能为NULL。
/// @return 成功返回1；条件不满足返回0。
/// @note 先初始化PI，并确保本周期目标解算和测速成功。
///       反馈无效、PI未就绪或时间无效时，输出清零、清除四轮积分并取消反馈资格。
///       空输出指针直接返回0；每份有效反馈最多用于一次本函数计算。
///       数值须有限；仅在同一主循环顺序调用，不操作硬件。
uint8_t App_Chassis_Calc_Output(float dt_s,
                               ChassisOutput *output);

/// @brief 清除底盘运动目标、积分和驱动请求。
/// @param output 接收全零驱动请求；允许NULL，此时仅复位内部状态。
/// @note 保留PI参数和就绪状态，取消当前反馈的使用资格。
///       不操作硬件，不代表电机已停止；调用者须执行零输出。
///       停止期间须继续周期测速；漏采样须通知测速接口重新建立起点。
///       不锁存禁止状态；恢复前须由上层管理使能，防止旧命令被再次写入。
///       仅在同一主循环顺序调用。
void App_Chassis_Stop(ChassisOutput *output);

/// @brief 执行一次底盘测速、目标处理和四轮PI计算。
/// @param config 底盘配置，只读，不保留指针。
/// @param encoder 本次四轮计数；NULL表示采样失败。
/// @param enabled 0表示禁止运行，非0表示允许运行。
/// @param dt_s 采样及控制间隔，单位s，必须大于0且有限。
/// @param output 接收四轮驱动请求，不能为NULL。
/// @return 完成控制计算返回1；禁止运行或任一步失败返回0。
/// @note 先初始化底盘和PI；所有输入数值必须有限。
///       停止或采样异常后须重新设置目标。
///       正常首次采样返回0并给出零输出，但保留目标，等待下一次测速。
///       固定周期在同一主循环顺序调用，停止期间也须调用。
///       更改计数配置前须重新初始化。
///       调用者每次都须执行返回的驱动请求，包括失败时的零请求。
///       本函数不操作硬件，不检测命令超时。
uint8_t App_Chassis_Update(const ChassisConfig *config,
                           const ChassisEncoder *encoder,
                           uint8_t enabled,
                           float dt_s,
                           ChassisOutput *output);
/// @brief 按轮位映射读取四轮编码器原始计数。
/// @param map 四轮接口映射，只读；必须是四个有效且互不重复的接口。
/// @param encoder 接收四轮计数，不是转速；不能为NULL。
/// @return 全部读取成功返回1；任一失败返回0，输出保持不变。
/// @note 编码器启动成功后，由同一控制任务调用；不保留指针。
///       四路依次读取，不是硬件同时采样；不修正计数方向。
uint8_t App_Chassis_Read_Encoder(const ChassisMotorMap *map,
                                ChassisEncoder *encoder);

/// @brief 完成一次底盘硬件读取、控制计算和输出。
/// @param config 底盘算法配置，不保留指针。
/// @param map 四个有效且互不重复的电机接口，不保留指针。
/// @param enabled 0禁止运行，非0允许运行。
/// @param dt_s 实际采样及控制间隔，单位s。
/// @return 正常计算并输出返回1；禁止运行、首次采样或失败返回0。
/// @note 底盘、PI、编码器和PWM初始化后，由同一控制任务周期调用。
///       输出失败时清除控制状态，并尝试将全部四路输出归零。
///       返回0不保证硬件归零成功；本函数不检测命令超时。
uint8_t App_Chassis_Control(const ChassisConfig *config,
                           const ChassisMotorMap *map,
                           uint8_t enabled,
                           float dt_s);
/// @brief 从零输出启动电机PWM，并启动编码器。
/// @return 两项初始化全部成功返回1，否则返回0。
/// @note CubeMX外设初始化完成后，由控制任务调用一次。
///       返回0时不得使能底盘；不配置PI，不支持运行中重新初始化。
uint8_t App_Chassis_Init_Hardware(void);
/// @brief 检查配置，初始化底盘软件、四轮PI和硬件。
/// @return 全部准备成功返回1，否则返回0。
/// @note CubeMX初始化完成后，由控制任务首次启动时调用一次。
///       不设置运动目标，不支持运行中重启。
///       返回0时不得允许运行。
uint8_t App_Chassis_Start(void);

/// @brief 使用本模块的底盘配置，执行一次控制。
/// @param map 四轮对应的电机接口，不保留指针。
/// @param enabled 0禁止运行，非0允许运行。
/// @param dt_s 本次实际控制间隔，单位s。
/// @return 正常控制返回1；禁止运行、首次采样或失败返回0。
/// @note App_Chassis_Start成功后，由同一控制任务周期调用。
uint8_t App_Chassis_Run(const ChassisMotorMap *map,
                       uint8_t enabled,
                       float dt_s);
// 取消当前整车运动请求并进入受控停车。
void App_Chassis_RequestStop(void);

#endif
