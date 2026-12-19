// 第一段路线与第二段断线的周期流程接口。
#ifndef APP_LINE_TASK_H
#define APP_LINE_TASK_H
#include <stdint.h>

// 任务阶段：0第一段循迹，1汇合观察，2汇合接线，3失败，4圆环，
// 5出圈后等待绿灯，6第二段循迹，7完成。
// 仅供底盘同一任务调用；调试器暂停后读取。冻结只停止记录，不停止车辆。
enum {
    LINE_FLOW_STAGE_FIRST = 0U,
    LINE_FLOW_STAGE_MERGE_OBSERVE = 1U,
    LINE_FLOW_STAGE_MERGE_PASS = 2U,
    LINE_FLOW_STAGE_FAILED = 3U,
    LINE_FLOW_STAGE_RING = 4U,
    LINE_FLOW_STAGE_WAIT_LIGHT = 5U,
    LINE_FLOW_STAGE_SECOND = 6U,
    LINE_FLOW_STAGE_DONE = 7U
};
/// @brief 视觉数字对应的路线编号。
enum {
    LINE_ROUTE_FOLD_LINE = 1U,
    LINE_ROUTE_RIGHT_ANGLE = 2U,
    LINE_ROUTE_CURVE = 3U
};
typedef struct {
    float total_m, follow_m, search_m, candidate_m; // 总里程、循迹里程、搜索里程、首次候选位置，米。
    uint32_t ticks;               // 已处理的循迹采样周期数。
    uint16_t head, count;          // 环形日志写入位置和有效记录数。
    uint8_t stage, route, candidate_count; // 当前阶段、视觉路线编号、候选确认计数。
    uint8_t route_start_done;      // 起步分叉动作是否已经接回普通循迹。
    float pass_m, pass_s, turn_m, second_m; // 汇合通过里程/时间、接线里程、第二段里程。
    uint8_t seen_black, center_count; // 是否见过全黑、接线后居中确认次数。
    int8_t curve_entry_side, curve_exit_side; // 预期汇合侧、已触发接线侧。
    int8_t curve_noise_side;       // 曲线汇合识别出的噪音侧：+左、-右。
    int8_t merge_follow_side, handoff_side; // 汇合接线方向、交给后续路线的方向。
    uint8_t curve_noise_count;     // 曲线噪音侧信号累计次数。
    uint8_t curve_reference_valid, curve_waiting; // 噪音侧基准有效、正在等对侧接线。
    float curve_wait_s;            // 等待曲线对侧接线的时间，秒。
    uint8_t stop_reason; // 1漏窗，2距离，3总时间，4恢复超时，5无历史，6其他禁止，7等待对侧出口超时。
} LineMergeTrialStatus;
typedef struct {
    uint32_t tick;                 // 本条日志对应的采样序号。
    float follow_m, search_m, vx, wz; // 循迹/搜索里程和底盘前进/转向目标。
    uint8_t pattern, stage, valid, searching; // 探头图案、路线阶段、采样有效和找线标志。
    int8_t merge_direction;        // 汇合方向：+左、-右、0关闭。
    uint8_t merge_valid, merge_accepted; // 汇合历史有效、候选已接受标志。
    float merge_offset, merge_age;  // 汇合偏差和偏差年龄，毫米/秒。
    uint8_t merge_recovery;        // 汇合恢复阶段代码。
    float merge_recovery_s;        // 汇合累计恢复时间，秒。
    uint8_t stop_reason, seen_black; // 停车原因和是否见过全黑。
    uint8_t merge_candidate;       // 当前是否存在待确认接线候选。
    float merge_candidate_offset, merge_trusted_wz; // 候选偏差和可靠转向角速度。
} LineMergeTrialEntry;
#define LINE_MERGE_TRIAL_LOG_SIZE 256U
extern volatile LineMergeTrialStatus line_merge_trial;
extern volatile LineMergeTrialEntry line_merge_trial_log[LINE_MERGE_TRIAL_LOG_SIZE];
extern volatile uint8_t line_merge_trial_freeze;
// 交接实时诊断，普通日志冻结后仍更新；可在调试器直接读取。
typedef struct {
    uint8_t merge_stage, merge_reason, lap_stage, lap_reason; // 汇合/圆环阶段及各自原因代码。
    uint8_t permitted, sensor_valid, pattern, searching, observe_only, remote_stop_reason; // 输出许可、传感器、图案、搜索、观察模式和循迹停车原因。
    float vx, wz, approach_m, pass_m, pass_s; // 目标速度、圆环接近里程、汇合通过里程和时间。
} LineHandoffDiagnostic;
extern volatile LineHandoffDiagnostic line_handoff_diag;
typedef struct {
    uint32_t tick_ms;
    float exit_m;
    uint8_t light, confidence, stage, lap_stage, exit_line_seen, corner_seen;
} LineLightEvent;
extern volatile LineLightEvent line_stop_light;
/// @brief 保存最近一帧有效红黄灯到达时的任务现场。
void App_Line_Task_RecordLight(uint32_t tick_ms, uint8_t light, uint8_t confidence);
/// @brief 自动循迹周期入口：更新阶段、执行控制并确认阶段结果。
uint8_t App_Line_Task_Run(uint8_t active, uint8_t permitted, float dt_s);

/// @brief 到终点后是否还在后退，1在后退（机械臂自动放置要等它退完）
uint8_t App_Line_Task_Backing(void);
/// @brief 自动模式进入时清除上次流程状态，不启动电机。
void App_Line_Task_Init(void);
#endif
