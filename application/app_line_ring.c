#include "app_line_ring.h"
#include "app_config.h"
#include <math.h>

// 保存上层路线任务给出的圆环方向和阶段。
void App_Line_Ring_SetDirection(AppLineRingState *state, int8_t side, uint8_t mode)
{
    if (!mode || (!state->mode && mode)) state->turn_memory = 0.0f;
    state->side = side > 0 ? 1 : (side < 0 ? -1 : 0);
    state->mode = mode;
}

// 将圆环方向写入普通找线记忆，并清理失效的宽黑计时。
void App_Line_Ring_Prepare(AppLineRingState *state, LineTrackState *follow,
                          const LinePattern *pattern)
{
    if (state->mode && state->side) {
        follow->search_side = state->side;
        if (pattern->black_count == 0U && follow->white_time == 0.0f) {
            const int8_t side = state->turn_memory != 0.0f ?
                (state->turn_memory > 0 ? 1 : -1) : state->side;
            follow->last_offset = side * 43.0f;
            follow->last_correction = state->turn_memory != 0.0f ?
                state->turn_memory : side * CHASSIS_REMOTE_LINE_SEARCH_RPS;
            follow->valid_age = 0.0f;
            follow->split_turn_active = 0U;
            follow->recovery_correction = follow->last_correction;
        }
    }
    if (pattern->black_count != LINE_SENSOR_COUNT) state->wide_crossing_s = 0.0f;
}

// 对全黑/宽黑进行阶段专用处理，避免普通循迹把多线平均成错误偏差。
uint8_t App_Line_Ring_Crossing(AppLineRingState *state, const AppLineFrame *frame,
    const LinePattern *pattern, float dt_s, uint8_t merging, ChassisSpeed *target,
    uint8_t permitted, uint8_t *result)
{
    if (pattern->black_count != LINE_SENSOR_COUNT) return 0U;

    switch (state->mode) {
    case APP_LINE_RING_MODE_EXIT:
    case APP_LINE_RING_MODE_EXIT_WIDE:
        if (!state->side) return 0U;
        state->wide_crossing_s += dt_s;
        if (state->wide_crossing_s >= CHASSIS_LAP_EXIT_BLACK_MAX_S) {
            frame->follow->failed = 1U;
            frame->sample->stop_reason = 13U;
            *result = 0U;
            return 1U;
        }
        target->vx = CHASSIS_LAP_TRIAL_SPEED_MPS;
        const float last = frame->follow->last_correction;
        const float correction = last * state->side > 0.0f ?
            copysignf(fminf(fabsf(last), CHASSIS_MERGE_PASS_TURN_RPS), last) : 0.0f;
        Line_Track_SetCorrection(target, correction);
        frame->follow->pd.valid = frame->follow->stable_count = frame->follow->center_confirmed = 0U;
        frame->follow->unclear_time = frame->follow->white_time = frame->follow->lost_time = 0.0f;
        *result = permitted;
        return 1U;
    default:
        break;
    }
    if (state->wide_crossing && !merging) {
        state->wide_crossing_s += dt_s;
        if (state->wide_crossing_s >= CHASSIS_CURVE_RECOVER_MAX_S) {
            frame->follow->failed = 1U;
            frame->sample->stop_reason = 13U;
            *result = 0U;
            return 1U;
        }
        target->vx = CHASSIS_CURVE_MERGE_SPEED_MPS;
        frame->follow->pd.valid = 0U;
        *result = permitted;
        return 1U;
    }
    return 0U;
}

// 多组信号时按当前圆环方向选取一组作为循迹偏差。
uint8_t App_Line_Ring_Select(const AppLineRingState *state, LineTrackState *follow,
    const LineInput *input, const LinePattern *pattern, uint8_t bits, float *offset)
{
    if (state->mode == APP_LINE_RING_MODE_OFF || pattern->group_count <= 1U)
        return 0U;
    if (state->mode == APP_LINE_RING_MODE_FOLLOW && bits != 17U) return 0U;

    static const float pos[LINE_SENSOR_COUNT] = {43, 15, 0, -15, -43};
    float best = -1000.0f;
    uint8_t found = 0U;
    for (uint8_t i = 0U; i < LINE_SENSOR_COUNT;) {
        if (!input->black[i]) { i++; continue; }
        float sum = 0.0f;
        uint8_t count = 0U;
        while (i < LINE_SENSOR_COUNT && input->black[i]) { sum += pos[i++]; count++; }
        const float value = sum / count;
        if (value * state->side > best) {
            best = value * state->side;
            *offset = value;
            found = 1U;
        }
    }
    if (found) follow->split_turn_active = follow->reverse_count = follow->turn_center_count = 0U;
    return found;
}
