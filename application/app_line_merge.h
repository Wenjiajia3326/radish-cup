#ifndef APP_LINE_MERGE_H
#define APP_LINE_MERGE_H

#include <stdint.h>
#include "line.h"
#include "app_line_frame.h"

/// @brief 曲线/折线汇合策略。
enum { CURVE_MERGE_OFF, CURVE_MERGE_BASELINE, CURVE_MERGE_NOISE_FIRST, CURVE_MERGE_LOCK_ENTRY };

typedef struct
{
    int8_t noise_side;             // 汇合中识别出的噪音侧：+左、-右。
    int8_t entry_side;             // 汇合接线方向：+左、-右。
    int8_t exit_side;              // 接线后检测到的对侧方向：+左、-右。
    uint8_t reference_valid;       // 噪音侧基准是否已经锁定。
} AppLineMergeDirection;

/// @brief 观察汇合信号并记录方向参考。
void App_Line_Merge_Observe(AppLineMergeDirection *state,
                            const LineInput *input, uint8_t allow_all_black,
                            uint8_t all_black);

typedef struct
{
    int8_t merge_direction;        // 当前汇合方向：+左、-右、0关闭。
    uint8_t merge_pass;            // 汇合状态：0普通、1接线通过、2失败。
    uint8_t merge_pass_started;    // 是否已经开始执行接线转向。
    uint8_t merge_pass_authorized; // 接线动作是否获得可靠候选授权。
    float merge_pass_correction;   // 当前接线动作的角速度，rad/s。
    float merge_recover_s;         // 当前一轮接线恢复计时，秒。
    float merge_recover_total_s;   // 汇合阶段累计恢复时间，秒。
    float merge_recover_correction;// 恢复期间沿用的转向角速度，rad/s。
    uint8_t merge_recovering;      // 是否处于接线动作后的恢复阶段。
    uint8_t merge_candidate_active;// 是否正在验证候选接线线组。
    uint8_t merge_candidate_center_count; // 候选接线后居中图案计数。
    float merge_trusted_correction;// 最近确认的可靠转向角速度，rad/s。
    float merge_action_wz;         // 当前/最近接线动作角速度，rad/s。
    float merge_action_offset;     // 建立动作时的线偏差，毫米。
    float merge_action_age;        // 最近接线动作距今时间，秒。
    uint8_t merge_action_valid;    // 接线动作记忆是否有效。
    uint8_t merge_candidate_driving;// 当前采样是否正在执行候选动作。
    float merge_offset;            // 最近确认的汇合线偏差，毫米。
    float merge_age;               // 可靠汇合偏差距今时间，秒。
    float merge_unclear;           // 汇合区域模糊图案累计时间，秒。
    uint8_t merge_valid;           // 可靠汇合偏差是否有效。
    uint8_t merge_pending_count;   // 待确认偏差连续采样次数。
    float merge_pending_offset;    // 待确认的汇合偏差，毫米。
    uint8_t curve_policy;          // 当前曲线/折线汇合策略，取值见 CURVE_MERGE_*。
    uint8_t curve_center_count;    // 曲线接线后居中图案计数。
    int8_t curve_noise_side;       // 已锁定的曲线噪音侧：+左、-右。
    int8_t curve_entry_side;       // 曲线汇合接线侧：+左、-右。
    int8_t curve_exit_side;        // 曲线接线后检测到的对侧：+左、-右。
    float curve_wait_s;            // 等待曲线对侧信号的时间，秒。
    int8_t reliable_side;          // 最近可靠线组所在侧：+左、-右。
    uint8_t reliable_count;        // 建立可靠线组方向所需的连续计数。
    float reliable_age;            // 最近可靠线组记忆距今时间，秒。
    uint8_t curve_reference_valid;// 曲线噪音侧基准是否有效。
} AppLineMergeState;

/// @brief 设置曲线/折线汇合策略。
void App_Line_Merge_SetPolicy(AppLineMergeState *state, uint8_t enabled);
/// @brief 设置汇合通过状态：0普通，1接线，2失败。
void App_Line_Merge_SetPass(AppLineMergeState *state, uint8_t pass_state);
/// @brief 设置汇合方向：+左、-右、0关闭。
void App_Line_Merge_SetDirection(AppLineMergeState *state, int8_t direction);
/// @brief 处理曲线噪音侧观察和接线触发；返回1表示本拍已接管。
uint8_t App_Line_Merge_UpdateCurve(AppLineMergeState *state, const AppLineFrame *frame, const LineInput *input, const LinePattern *pattern,
                                float sample_dt, ChassisSpeed *target,
                                uint8_t permitted, uint8_t *result);
/// @brief 执行汇合通过/恢复动作；返回1表示本拍已接管。
uint8_t App_Line_Merge_UpdatePass(AppLineMergeState *state, const AppLineFrame *frame, const LinePattern *pattern, float sample_dt,
                               ChassisSpeed *target, uint8_t permitted,
                               uint8_t *result);
/// @brief 选择汇合候选线组并校验偏差；返回1表示本拍已接管。
uint8_t App_Line_Merge_Select(AppLineMergeState *state, const AppLineFrame *frame,
    const LineInput *input, const LinePattern *pattern, float *offset,
    float sample_dt, ChassisSpeed *target, uint8_t permitted, uint8_t *result,
    uint8_t *selected);
/// @brief 更新汇合历史供恢复和诊断使用。
void App_Line_Merge_Record(AppLineMergeState *state, const AppLineFrame *frame, const ChassisSpeed *target, uint8_t permitted);
/// @brief 清空汇合算法运行状态。
void App_Line_Merge_Reset(AppLineMergeState *state);

#endif
