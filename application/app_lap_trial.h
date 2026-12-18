#ifndef APP_LAP_TRIAL_H
#define APP_LAP_TRIAL_H
#include <stdint.h>
// 同一底盘任务内的圆环观察状态；仅下发选线策略，不直接驱动电机。
enum { LAP_TRIAL_IDLE, LAP_TRIAL_APPROACH, LAP_TRIAL_ENTER, LAP_TRIAL_FOLLOW,
       LAP_TRIAL_EXIT, LAP_TRIAL_HANDOFF, LAP_TRIAL_FAILED,
       LAP_TRIAL_EXIT_ARMED };
typedef struct {
    uint8_t stage;                 // 当前圆环阶段，取值见 LAP_TRIAL_*。
    uint8_t stop_reason;           // 失败/超限原因代码；0表示无。
    uint8_t entry_count, center_count, exit_count; // 入口、居中、出口候选计数。
    uint8_t exit_line_seen, corner_seen; // 已见出口线、之后是否经过全白转角。
    int8_t turn_side, entry_side;  // 绕环方向和实际确认的入口侧：+左、-右。
    int8_t reference_side;         // 期望入口侧：+左、-右；0表示依据探头观察。
    float entry_candidate_offset;  // 当前入口候选偏差，毫米。
    float approach_m, lap_m, lap_rad, exit_m; // 接近、绕环、累计转角、出口后里程。
    float total_s, phase_s;        // 总计时和当前阶段计时，秒。
} LapTrialStatus;
extern volatile LapTrialStatus lap_trial;
typedef struct { float elapsed_s, approach_m, lap_m, lap_rad; uint8_t stage, pattern, stop_reason; int8_t reference_side, entry_side; uint8_t entry_count; } LapTrialEntry; // 圆环调试日志的一条采样记录。
#define LAP_TRIAL_LOG_SIZE 96U
extern volatile LapTrialEntry lap_trial_log[LAP_TRIAL_LOG_SIZE];
extern volatile uint16_t lap_trial_head, lap_trial_count;
// 记录当前圆环状态和探头图案；终止状态只记录一次。
void App_Lap_Trial_Record(uint8_t pattern);
// 清空圆环状态及调试日志。
void App_Lap_Trial_Reset(void);
// 从当前里程、航向和入口参考侧开始圆环观察。
void App_Lap_Trial_Start(float odo, float yaw, int8_t reference_side);
// 判断当前里程是否落在圆环入口识别窗口。
uint8_t App_Lap_Trial_InEntryWindow(float odo);
// 达到绕行里程下限时提前开放出口选线。
void App_Lap_Trial_OpenExit(float odo,uint8_t searching);
// 按传感器、编码器和航向更新圆环阶段；不直接设置电机目标。
void App_Lap_Trial_Update(uint8_t pattern, uint8_t valid, uint8_t searching,
                          uint8_t permitted, float dt, float odo, float yaw, uint8_t yaw_valid);
#endif
