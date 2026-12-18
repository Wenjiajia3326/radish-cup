#ifndef APP_LINE_RING_H
#define APP_LINE_RING_H
#include "app_line_frame.h"

enum {
    APP_LINE_RING_MODE_OFF = 0U,
    APP_LINE_RING_MODE_ENTRY = 1U,
    APP_LINE_RING_MODE_EXIT = 2U,
    APP_LINE_RING_MODE_FOLLOW = 3U,
    APP_LINE_RING_MODE_EXIT_WIDE = 4U
};

/// @brief 圆环选线状态；进出环判定由 app_lap_trial 负责。
typedef struct {
    int8_t side;                   // 当前入口/绕环/出口选线偏向：+左、-右。
    uint8_t mode, wide_crossing;   // 圆环阶段选线模式及是否启用宽黑处理。
    float turn_memory;             // 圆环阶段最近可靠转向记忆，rad/s。
    float wide_crossing_s;         // 连续全黑或宽黑状态持续时间，秒。
} AppLineRingState;

/// @brief 设置圆环阶段的选线方向和模式；关闭模式不应用选线偏置。
void App_Line_Ring_SetDirection(AppLineRingState *state, int8_t side, uint8_t mode);
/// @brief 根据圆环方向初始化找线记忆并更新宽黑计时。
void App_Line_Ring_Prepare(AppLineRingState *state, LineTrackState *follow,
                          const LinePattern *pattern);
/// @brief 处理出口全黑或曲线宽黑；返回1表示本拍已接管。
uint8_t App_Line_Ring_Crossing(AppLineRingState *state, const AppLineFrame *frame,
    const LinePattern *pattern, float dt_s, uint8_t merging, ChassisSpeed *target,
    uint8_t permitted, uint8_t *result);
/// @brief 多线图案下按圆环方向选择线组；返回1表示成功。
uint8_t App_Line_Ring_Select(const AppLineRingState *state, LineTrackState *follow,
    const LineInput *input, const LinePattern *pattern, uint8_t bits, float *offset);
#endif
