#include "line_follow.h"
#include <math.h>

enum {
    LINE_PATTERN_ALTERNATING = 0x15U,
    LINE_RECOVERY_UNCLEAR_STOP = 10U,
    LINE_RECOVERY_LOST_STOP = 11U,
    LINE_RECOVERY_WHITE_STOP = 12U,
    LINE_RECOVERY_BLACK_STOP = 13U
};

void Line_Track_Reset(LineTrackState *state, const LineTrackConfig *config)
{
    *state = (LineTrackState){0};
    state->valid_age = config->memory_s + 1.0f;
}

void Line_Track_Tick(LineTrackState *state, const LineTrackConfig *config, float dt_s)
{
    state->valid_age = fminf(state->valid_age + dt_s, config->memory_s + 1.0f);
    if (state->split_turn_active) state->split_turn_age += dt_s;
    if (state->split_turn_age > config->split_hold_s) state->split_turn_active = 0U;
    state->center_pattern_age = fminf(state->center_pattern_age + dt_s,
                                     config->center_confidence_hold_s + 1.0f);
}

static uint8_t Select_Turn_Group(const LineInput *input, float direction, float *offset)
{
    static const float position[5] = {43.0f,15.0f,0.0f,-15.0f,-43.0f};
    uint8_t found = 0U;
    for (uint8_t i=0U; i<LINE_SENSOR_COUNT;) {
        if (!input->black[i]) { i++; continue; }
        float sum = 0.0f;
        uint8_t count = 0U;
        while (i<LINE_SENSOR_COUNT && input->black[i]) {
            sum += position[i++];
            count++;
        }
        const float candidate = sum / count;
        if (count >= 2U && candidate * direction > 0.0f) {
            if (found) return 0U; // 候选不唯一时不猜。
            *offset = candidate;
            found = 1U;
        }
    }
    return found;
}

void Line_Track_SetCorrection(ChassisSpeed *target, float correction)
{
    target->vy = 0.0f;
    target->wz = correction;
}

// 更新转向记忆；返回1表示当前图案已被保护逻辑接管。
static uint8_t Update_Turn_Memory(LineTrackState *state, const LineTrackConfig *config,
    const LineInput *input, const LinePattern *pattern, float *offset,
    float sample_dt, const LineTrackOptions *options, ChassisSpeed *target,
    uint8_t permitted, uint8_t *result)
{
    if (options->allow_turn_memory && state->split_turn_active && pattern->group_count > 1U) {
        float group_offset;
        if (Select_Turn_Group(input, state->turn_offset, &group_offset))
            *offset = group_offset;
    }

    if (options->allow_turn_memory && !state->split_turn_active &&
        pattern->group_count == 1U && pattern->black_count >= 3U &&
        fabsf(*offset) >= config->memory_min_mm) {
        state->split_turn_active = 1U;
        state->split_turn_age = 0.0f;
        state->reverse_count = state->turn_center_count = 0U;
        state->turn_offset = *offset;
        state->turn_correction = Line_Calc_Turn(*offset, config->kp, config->max_turn_rps);
    }

    const uint8_t split_edges =
        (pattern->left_black && pattern->right_black && pattern->middle_count == 0U) ||
        (!pattern->left_black && !pattern->right_black && input->black[1] &&
         !input->black[2] && input->black[3]);
    if (split_edges && !options->group_selected) {
        state->turn_center_count = 0U;
        state->reverse_count = 0U;
        if (!state->split_turn_active &&
            state->valid_age <= 2.0f * config->period_s + 0.000001f &&
            fabsf(state->last_offset) >= config->memory_min_mm) {
            state->split_turn_active = 1U;
            state->split_turn_age = 0.0f;
            state->reverse_count = 0U;
            state->turn_offset = state->last_offset;
            state->turn_correction = state->last_correction;
        }
        state->stable_count = state->center_confirmed = state->pd.valid = 0U;
        state->unclear_time += sample_dt;
        state->lost_time += sample_dt;
        if (state->unclear_time >= config->unclear_timeout_s ||
            state->lost_time >= config->recovery_timeout_s) {
            state->stop_reason = LINE_RECOVERY_UNCLEAR_STOP;
            state->failed = 1U;
        }
        if (state->split_turn_active && !state->failed)
            Line_Track_SetCorrection(target, state->turn_correction);
        *result = state->failed ? 0U : permitted;
        return 1U;
    }

    if (state->split_turn_active) {
        const uint8_t opposite = *offset * state->turn_offset < 0.0f &&
            fabsf(*offset) >= config->memory_min_mm;
        if (opposite && pattern->black_count == 1U) {
            state->turn_center_count = 0U;
            if (++state->reverse_count < 3U) {
                state->stable_count = state->center_confirmed = state->pd.valid = 0U;
                Line_Track_SetCorrection(target, state->turn_correction);
                *result = permitted;
                return 1U;
            }
            state->split_turn_active = state->reverse_count = 0U;
        } else {
            state->reverse_count = 0U;
            const uint8_t middle = input->black[2] && pattern->group_count == 1U &&
                !pattern->left_black && !pattern->right_black && pattern->middle_count < 3U;
            if (middle) {
                if (++state->turn_center_count >= 3U) state->split_turn_active = 0U;
            } else {
                state->turn_center_count = 0U;
                if (opposite) state->split_turn_active = 0U;
            }
        }
    }
    return 0U;
}

// 根据图案稳定度选择循迹前进速度。
static void Update_Follow_Speed(LineTrackState *state, const LineTrackConfig *config,
    const LineInput *input, const LinePattern *pattern, float offset, float demand,
    const LineTrackOptions *options, ChassisSpeed *target)
{
    const uint8_t center_single = input->black[1] == 0U && input->black[2] != 0U &&
                                  input->black[3] == 0U;
    const uint8_t center_pair_left = input->black[1] != 0U && input->black[2] != 0U &&
                                     input->black[3] == 0U;
    const uint8_t center_pair_right = input->black[1] == 0U && input->black[2] != 0U &&
                                      input->black[3] != 0U;
    const uint8_t center_candidate = pattern->left_black == 0U &&
        pattern->right_black == 0U && pattern->group_count == 1U &&
        (center_single || center_pair_left || center_pair_right) &&
        fabsf(offset) <= 8.0f && fabsf(demand) <= config->turn_threshold_rps;
    const uint8_t pattern_bits = (uint8_t)(input->black[0] |
        (input->black[1] << 1U) | (input->black[2] << 2U) |
        (input->black[3] << 3U) | (input->black[4] << 4U));
    const uint8_t confidence_pattern = pattern_bits == LINE_PATTERN_ALTERNATING;
    const uint8_t center_hold = !options->group_selected && state->center_confirmed &&
        confidence_pattern && state->center_pattern_age <= config->center_confidence_hold_s;
    target->vx = config->slow_mps;
    if (pattern->left_black || pattern->right_black) {
        target->vx = config->edge_mps;
        if (!center_hold) {
            state->stable_count = 0U;
            state->center_confirmed = 0U;
        }
    } else if (center_candidate) {
        if (state->stable_count < config->stable_count) state->stable_count++;
        if (state->stable_count >= config->stable_count) {
            state->center_confirmed = 1U;
            state->center_pattern_age = 0.0f;
            target->vx = config->forward_mps;
        }
    } else if (center_hold) {
        if (state->stable_count >= config->stable_count)
            target->vx = config->forward_mps;
    } else {
        state->stable_count = 0U;
        state->center_confirmed = 0U;
    }
    target->vx *= options->speed_scale;
}

// 有线时按当前偏差纠偏，并维护转弯保护与居中确认。
uint8_t Line_Track_Update(LineTrackState *state, const LineTrackConfig *config,
    const LineInput *input, const LinePattern *pattern, float offset, float sample_dt,
    const LineTrackOptions *options, ChassisSpeed *target, uint8_t permitted)
{
    state->updated = 0U;
    uint8_t handled_result;
    if (Update_Turn_Memory(state, config, input, pattern, &offset, sample_dt,
            options, target, permitted, &handled_result))
        return handled_result;

    state->searching = 0U;
    // 偏差保留毫米单位；滤波时间常数为0时直接使用测量值。
    state->last_offset = offset;
    if (fabsf(offset) >= config->memory_min_mm)
        state->search_side = offset > 0.0f ? 1 : -1;
    state->valid_age = 0.0f;

    state->lost_time = 0.0f;
    state->white_time = state->unclear_time = 0.0f;

    const float demand = Line_Follow_CalculateTurn(
        &state->pd, offset, sample_dt, &config->pd);
    const float correction_limit = config->max_turn_rps;
    Update_Follow_Speed(state, config, input, pattern, offset, demand,
                        options, target);
    state->last_correction = fmaxf(-correction_limit, fminf(demand, correction_limit));

    Line_Track_SetCorrection(target, state->last_correction);
    if (state->split_turn_active && state->last_correction * state->turn_offset > 0.0f)
        state->turn_correction = state->last_correction; // 同向接线可减小转速，零偏差不抹掉方向记忆。
    state->updated = 1U;
    return permitted;
}

// 全白和全黑恢复，共用连续丢线预算。
uint8_t Line_Track_Recover(LineTrackState *state, const LineTrackConfig *config,
    const LinePattern *pattern, float sample_dt, ChassisSpeed *target,
    uint8_t permitted)
{

    state->reverse_count = 0U;
    state->turn_center_count = 0U;
    state->pd.valid = state->stable_count = 0U;
    state->lost_time += sample_dt;
    if (state->lost_time + 0.000001f >= config->recovery_timeout_s) {
        state->stop_reason = LINE_RECOVERY_LOST_STOP;
        state->failed = 1U;
        return 0U;
    }

    if (pattern->black_count == 0U) {
        state->unclear_time = 0.0f;
        if (state->white_time == 0.0f) {
            state->recovery_correction = state->valid_age <= config->memory_s &&
                fabsf(state->last_offset) >= config->memory_min_mm
                ? state->last_correction : 0.0f;
            if (state->split_turn_active) {
                state->recovery_correction = state->turn_correction;
            }
        }
        state->white_time += sample_dt;
        if (state->white_time + 0.000001f >= config->search_timeout_s) {
            state->stop_reason = LINE_RECOVERY_WHITE_STOP;
            state->failed = 1U;
            return 0U;
        }
        if (state->recovery_correction == 0.0f) {
            const int8_t side = state->search_side ? state->search_side :
                (state->white_time < 1.0f || state->white_time >= 3.0f ? 1 : -1);
            Line_Track_SetCorrection(target, side * config->search_rps);
        }
        if (state->recovery_correction != 0.0f) {
            if (state->white_time <= config->white_grace_s) {
                target->vx = config->white_grace_mps;
                Line_Track_SetCorrection(target, state->recovery_correction);
            } else {
                Line_Track_SetCorrection(target, copysignf(config->search_rps, state->recovery_correction));
            }
        }
    } else {
        state->white_time = 0.0f;
        state->unclear_time += sample_dt;
        if (state->unclear_time + 0.000001f >= config->unclear_timeout_s) {
            state->stop_reason = LINE_RECOVERY_BLACK_STOP;
            state->failed = 1U;
            return 0U;
        }
    }

    return permitted;
}
