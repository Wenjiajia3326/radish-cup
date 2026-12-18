#include "app_line_merge.h"
#include "app_config.h"
#include <math.h>

// 锁定首次明确单侧为噪音侧；对侧出现后记录接线出口。
void App_Line_Merge_Observe(AppLineMergeDirection *state,
                            const LineInput *input, uint8_t allow_all_black,
                            uint8_t all_black)
{
    if (state->exit_side) return;

    uint8_t left = 0U;
    uint8_t right = 0U;
    for (uint8_t i = 0U; i < LINE_SENSOR_COUNT;) {
        if (!input->black[i]) {
            i++;
            continue;
        }
        const uint8_t first = i;
        while (i < LINE_SENSOR_COUNT && input->black[i]) i++;
        if (i <= 2U || (first == 0U && i == 3U)) left = 1U;
        if (first >= 3U || (first == 2U && i == 5U)) right = 1U;
    }

    if (!state->noise_side) {
        if (left == right) return;
        state->noise_side = left ? 1 : -1;
        state->entry_side = -state->noise_side;
        state->reference_valid = 1U;
        return;
    }

    const uint8_t opposite = state->entry_side > 0 ? left : right;
    if (opposite || (allow_all_black && all_black))
        state->exit_side = state->entry_side;
}


// 切换策略时清除上一种汇合策略留下的方向和等待状态。
void App_Line_Merge_SetPolicy(AppLineMergeState *state, uint8_t enabled)
{
    if (enabled != state->curve_policy) {
        state->curve_entry_side = state->curve_exit_side = 0;
        state->curve_center_count = 0U;
        
        state->curve_noise_side = 0;

        state->curve_wait_s = 0.0f;
        state->curve_reference_valid = 0U;

    }
    state->curve_policy = enabled;
}

// 根据当前曲线策略观察噪音侧和对侧出口信号。
static void Observe_Curve_Exit(AppLineMergeState *state, const LineInput *input, uint8_t all_black)
{
    if (!state->curve_policy || state->curve_exit_side) return;
    AppLineMergeDirection direction = {
        state->curve_noise_side, state->curve_entry_side, state->curve_exit_side, state->curve_reference_valid
    };
    App_Line_Merge_Observe(&direction, input,
        state->curve_policy == CURVE_MERGE_LOCK_ENTRY, all_black);
    state->curve_noise_side = direction.noise_side;
    state->curve_entry_side = direction.entry_side;
    state->curve_exit_side = direction.exit_side;
    state->curve_reference_valid = direction.reference_valid;
    if (state->curve_exit_side) state->merge_candidate_active = 1U;
}

// 在曲线出口侧线组中选择候选偏差，并判断是否已回到中线。
static uint8_t Select_Curve_Exit(AppLineMergeState *state, const LineInput *input, const LinePattern *pattern, float *offset)
{
    static const float pos[5]={43,15,0,-15,-43};
    float best=-1000.0f;
    uint8_t found=0U;
    for(uint8_t i=0;i<5U;) {
        if(!input->black[i]) { i++; continue; }
        float sum=0.0f;
        uint8_t count=0U;
        while(i<5U && input->black[i]) { sum+=pos[i++]; count++; }
        const float value=sum/count;
        if(count>3U || value*state->curve_exit_side < -7.5f) continue;
        if(value*state->curve_exit_side>best) {
            best=value*state->curve_exit_side;
            *offset=value;
            found=1U;
        }
    }
    if(!found) return 0U;
    state->merge_pending_offset=*offset;
    const uint8_t center=pattern->group_count==1U && pattern->black_count<=2U &&
        input->black[2] && !pattern->left_black && !pattern->right_black;
    state->merge_candidate_active=!center;
    return center ? 1U : 2U;
}

// 更新汇合通过状态；状态切换时清除本阶段候选和恢复计时。
void App_Line_Merge_SetPass(AppLineMergeState *state, uint8_t pass_state)
{
    if (pass_state != state->merge_pass) {
        state->merge_pass_started = state->merge_pass_authorized = state->merge_recovering = 0U;
        state->merge_candidate_active = state->merge_candidate_center_count = 0U;
        state->merge_action_valid = 0U;
        state->merge_pending_count = 0U;
        state->merge_recover_s = state->merge_recover_total_s = 0.0f;
    }
    state->merge_pass = pass_state;
}

// 更新汇合偏转方向；方向改变时丢弃旧方向对应的历史。
void App_Line_Merge_SetDirection(AppLineMergeState *state, int8_t direction)
{
    direction = direction > 0 ? 1 : (direction < 0 ? -1 : 0);
    if (direction != state->merge_direction) {
        state->merge_valid = state->merge_pending_count = 0U;
        state->merge_candidate_active = state->merge_candidate_center_count = 0U;
        state->merge_action_valid = 0U;
        state->merge_age = state->merge_unclear = 0.0f;
    }
    state->merge_direction = direction;
}

// 候选距离相同时，优先保留汇合方向一侧的线组。
static uint8_t Prefer_Merge_Candidate(float candidate, float chosen,
                                      int8_t direction)
{
    if (candidate * direction > 0.0f && chosen * direction <= 0.0f)
        return 1U;

    if (chosen * direction > 0.0f && candidate * direction <= 0.0f)
        return 0U;

    return 2U;
}

// 按近期可靠偏差，从多组探头信号中选择连续性最好的线组。
static uint8_t Select_Merge_Group(AppLineMergeState *state, const LineInput *input, float *offset)
{
    static const float position[5] = {43.0f,15.0f,0.0f,-15.0f,-43.0f};
    const uint8_t recent = state->merge_valid && state->merge_age <= CHASSIS_MERGE_GROUP_MEMORY_S + 0.000001f;
    float best = 1000.0f, chosen = 0.0f;
    uint8_t found = 0U, tied = 0U;
    for (uint8_t i = 0U; i < LINE_SENSOR_COUNT;) {
        if (!input->black[i]) { i++; continue; }
        float sum = 0.0f;
        uint8_t count = 0U;
        while (i < LINE_SENSOR_COUNT && input->black[i]) {
            sum += position[i++]; count++;
        }
        const float candidate = sum / count;
        if (count >= 3U) continue; // 宽黑不能作为可靠路线。
        if (!recent) continue; // 无近期可靠组时不猜测。
        const float distance = fabsf(candidate - state->merge_offset);
        if (distance > CHASSIS_MERGE_GROUP_JUMP_MM) continue;
        if (distance < best - 0.001f) {
            best = distance; chosen = candidate; found = 1U; tied = 0U;
        } else if (fabsf(distance - best) <= 0.001f) {
            const uint8_t preference = Prefer_Merge_Candidate(
                candidate, chosen, state->merge_direction);
            if (preference == 1U) {
                chosen = candidate;
                tied = 0U;
            } else if (preference == 2U) {
                tied = 1U;
            }
        }
    }
    if (!found || tied) return 0U;
    *offset = chosen;
    return 1U;
}

// 从新接线候选中寻找与本次接线动作位置相符的唯一线组。
static uint8_t Select_Candidate_Group(AppLineMergeState *state, const LineInput *input, float *offset)
{
    static const float position[5] = {43.0f,15.0f,0.0f,-15.0f,-43.0f};
    state->merge_candidate_center_count = 0U;
    if (!state->merge_action_valid || state->merge_action_age > CHASSIS_MERGE_GROUP_MEMORY_S) return 0U;
    float chosen = 0.0f;
    uint8_t found = 0U;
    for (uint8_t i=0U; i<LINE_SENSOR_COUNT;) {
        if (!input->black[i]) { i++; continue; }
        float sum=0.0f;
        uint8_t count=0U;
        while (i<LINE_SENSOR_COUNT && input->black[i]) { sum+=position[i++]; count++; }
        const float candidate=sum/count;
        if (count>=3U || fabsf(candidate-state->merge_action_offset)>CHASSIS_MERGE_CANDIDATE_STEP_MM) continue;
        if (candidate*state->merge_action_offset<0.0f &&
            !(fabsf(candidate)<=7.5f && fabsf(state->merge_action_offset)<=7.5f)) continue;
        if (found) return 0U; // 多个可连续候选时不猜。
        chosen=candidate; found=1U;
    }
    if (!found) return 0U;
    *offset=state->merge_pending_offset=chosen;
    state->merge_pending_count=3U;
    return 2U;
}

// 校验单组接线结果；确认后才写入可靠汇合历史。
static uint8_t Accept_Merge_Single(AppLineMergeState *state, const LineInput *input, const LinePattern *pattern, float offset)
{
    if (pattern->black_count >= 3U) {
        state->merge_pending_count = 0U;
        return 0U;
    }
    const uint8_t recent = state->merge_valid && state->merge_age <= CHASSIS_MERGE_GROUP_MEMORY_S + 0.000001f;
    const uint8_t reversal = state->merge_valid && offset * state->merge_offset < 0.0f;
    // V3.2.3：恢复/突变后的窄线先试接；稳定存在不等于可靠历史。
    if (state->merge_pass == 1U && (state->merge_candidate_active || !recent || reversal ||
        fabsf(offset - state->merge_offset) > CHASSIS_MERGE_GROUP_JUMP_MM)) {
        state->merge_candidate_active = 1U;
        const uint8_t continuous = state->merge_pending_count &&
            (offset * state->merge_pending_offset >= 0.0f ||
             (fabsf(offset) <= 7.5f && fabsf(state->merge_pending_offset) <= 7.5f)) &&
            fabsf(offset - state->merge_pending_offset) <= CHASSIS_MERGE_CANDIDATE_STEP_MM;
        if (!continuous) {
            state->merge_pending_count = 1U;
            state->merge_candidate_center_count = 0U;
        } else if (state->merge_pending_count < 3U) state->merge_pending_count++;
        state->merge_pending_offset = offset;
        if (state->merge_pending_count < 3U) return 0U;
        const uint8_t center = input->black[2] && !pattern->left_black && !pattern->right_black;
        if (center) {
            if (++state->merge_candidate_center_count >= CHASSIS_MERGE_EXIT_COUNT) {
                state->merge_candidate_active = state->merge_candidate_center_count = state->merge_pending_count = 0U;
                return 1U;
            }
        } else state->merge_candidate_center_count = 0U;
        return 2U; // 正常转向接线，但不更新可靠偏差/找线方向，也不计任务完成。
    }
    if ((recent && !reversal && fabsf(offset - state->merge_offset) <= CHASSIS_MERGE_GROUP_JUMP_MM) ||
        (!state->merge_valid && input->black[2] && pattern->black_count == 1U)) {
        state->merge_pending_count = 0U;
        return 1U;
    }
    // 允许回到中央或沿预期出口重新接线；反侧孤点不直接覆盖方向。
    if (!(state->merge_pass == 1U && state->merge_pass_started) &&
        !input->black[2] && offset * state->merge_direction <= 0.0f) {
        state->merge_pending_count = 0U;
        return 0U;
    }
    if (!state->merge_pending_count || fabsf(offset - state->merge_pending_offset) > 0.001f) {
        state->merge_pending_offset = offset;
        state->merge_pending_count = 1U;
    } else if (state->merge_pending_count < 3U) state->merge_pending_count++;
    return state->merge_pending_count >= 3U;
}

// 按当前阶段选择候选来源，传感器组合规则保持各自独立。
static uint8_t Select_Candidate(AppLineMergeState *state, const LineInput *input,
                                const LinePattern *pattern, float *offset)
{
    if (state->curve_policy && state->curve_exit_side && state->merge_pass == 1U)
        return Select_Curve_Exit(state, input, pattern, offset);

    if (pattern->group_count <= 1U)
        return Accept_Merge_Single(state, input, pattern, *offset);

    state->merge_pending_count = 0U;
    if (state->merge_candidate_active)
        return Select_Candidate_Group(state, input, offset);

    return Select_Merge_Group(state, input, offset);
}

// 计算本拍汇合试接速度，并应用恢复阶段的速度限制。
static float TrialSpeed(AppLineMergeState *state)
{
    return state->curve_policy ? CHASSIS_CURVE_MERGE_SPEED_MPS : CHASSIS_MERGE_TRIAL_SPEED_MPS;
}

// 汇合候选短时无效时沿可靠方向恢复，并累计恢复预算。
static uint8_t Recover(AppLineMergeState *state, const AppLineFrame *frame, ChassisSpeed *target, float dt_s, uint8_t reason, uint8_t permitted)
{
    state->merge_candidate_active = 1U;
    state->merge_candidate_center_count = 0U;
    if (!state->merge_recovering) {
        state->merge_recovering = 1U;
        state->merge_recover_s = 0.0f;
        state->merge_recover_correction = fmaxf(-CHASSIS_MERGE_RECOVER_TURN_RPS,
            fminf(state->merge_action_valid ? state->merge_action_wz : state->merge_trusted_correction, CHASSIS_MERGE_RECOVER_TURN_RPS));
    }
    if (state->curve_policy && state->curve_exit_side && state->merge_pass == 1U)
        state->merge_recover_correction = state->curve_exit_side * CHASSIS_MERGE_RECOVER_TURN_RPS;
    // 当前接线动作只短时延续；过期归零，不突然反向使用旧历史。
    if (!state->curve_exit_side && state->merge_action_valid && state->merge_action_age > CHASSIS_MERGE_GROUP_MEMORY_S)
        state->merge_recover_correction = 0.0f;
    state->merge_recover_s += dt_s;
    state->merge_recover_total_s += dt_s;
    frame->sample->merge_recovery = reason; // 1全白，2选组/窄线待确认。
    frame->follow->pd.valid = frame->follow->stable_count = frame->follow->center_confirmed = 0U;
    if (!state->merge_valid || state->merge_recover_total_s + 0.000001f >=
        (state->curve_policy ? CHASSIS_CURVE_RECOVER_MAX_S : CHASSIS_MERGE_RECOVER_MAX_S)) {
        frame->sample->merge_stop_reason = state->merge_valid ? 2U : 1U;
        frame->sample->stop_reason = 15U;
        frame->follow->failed = 1U;
        return 0U;
    }
    // 无可信转向时不猜左右，也不盲推；仍允许后续稳定窄线接管。
    if (fabsf(state->merge_recover_correction) > 0.000001f) {
        if (state->merge_recover_s <= CHASSIS_MERGE_RECOVER_GRACE_S)
            target->vx = CHASSIS_MERGE_RECOVER_MPS;
        Line_Track_SetCorrection(target, state->merge_recover_correction);
    }
    return permitted;
}

// 当前候选不可用时，分别处理通过动作恢复与普通汇合窗口保持。
static uint8_t Hold_Unaccepted(AppLineMergeState *state, const AppLineFrame *frame,
                               float sample_dt, ChassisSpeed *target,
                               uint8_t permitted, uint8_t *result)
{
    if (state->merge_pass == 1U) {
        *result = Recover(state, frame, target, sample_dt, 2U, permitted);
        return 1U;
    }

    state->merge_unclear += sample_dt;
    frame->follow->lost_time += sample_dt;
    frame->follow->pd.valid = 0U;
    frame->follow->stable_count = 0U;
    frame->follow->center_confirmed = 0U;

    if (state->merge_valid &&
        state->merge_age <= CHASSIS_MERGE_GROUP_MEMORY_S + 0.000001f)
        Line_Track_SetCorrection(target, frame->follow->last_correction);

    if (state->merge_unclear >= CHASSIS_REMOTE_LINE_UNCLEAR_TIMEOUT_S ||
        frame->follow->lost_time >= CHASSIS_REMOTE_LINE_RECOVERY_TIMEOUT_S) {
        frame->sample->stop_reason = 9U;
        frame->follow->failed = 1U;
    }

    *result = frame->follow->failed ? 0U : permitted;
    return 1U;
}

// 执行曲线/折线汇合观察；接线动作开始后返回1接管本拍。
uint8_t App_Line_Merge_UpdateCurve(AppLineMergeState *state, const AppLineFrame *frame, const LineInput *input, const LinePattern *pattern,
                                float sample_dt, ChassisSpeed *target,
                                uint8_t permitted, uint8_t *result)
{
    if (!state->curve_policy) return 0U;

    Observe_Curve_Exit(state, input, pattern->black_count == LINE_SENSOR_COUNT);
    target->vx = TrialSpeed(state);
    frame->follow->split_turn_active = frame->follow->reverse_count = frame->follow->turn_center_count = 0U;
    if (!state->curve_exit_side) {
        state->curve_wait_s += sample_dt;
        frame->sample->curve_waiting = 1U;
        frame->follow->pd.valid = frame->follow->stable_count = frame->follow->center_confirmed = 0U;
        *result = permitted;
        return 1U;
    }

    float offset = 0.0f;
    const uint8_t accepted = Select_Curve_Exit(state, input, pattern, &offset);
    if (accepted) {
        state->merge_recover_total_s = 0.0f;
        frame->sample->merge_accepted = accepted == 1U;
        frame->sample->searching = 0U;
        const float correction = Line_Calc_Turn(offset, CHASSIS_REMOTE_LINE_KP,
                                                CHASSIS_REMOTE_LINE_MAX_TURN_RPS);
        Line_Track_SetCorrection(target, correction);
        frame->follow->last_correction = correction;
        frame->follow->last_offset = offset;
        frame->follow->search_side = state->curve_exit_side;
        frame->follow->valid_age = 0.0f;
    } else {
        state->merge_recover_total_s += sample_dt;
        if (state->merge_recover_total_s >= CHASSIS_CURVE_RECOVER_MAX_S) {
            frame->follow->failed = 1U;
            frame->sample->stop_reason = 15U;
            frame->sample->merge_stop_reason = 2U;
            *result = 0U;
            return 1U;
        }
        Line_Track_SetCorrection(target, state->curve_exit_side * CHASSIS_MERGE_RECOVER_TURN_RPS);
    }

    frame->follow->pd.valid = 0U;
    *result = permitted;
    return 1U;
}

// 执行已经授权的汇合转向和接线后恢复。
uint8_t App_Line_Merge_UpdatePass(AppLineMergeState *state, const AppLineFrame *frame, const LinePattern *pattern, float sample_dt,
                               ChassisSpeed *target, uint8_t permitted,
                               uint8_t *result)
{
    if (state->merge_pass == 1U && !state->merge_pass_authorized) {
        if (!state->merge_direction || !state->merge_valid ||
            state->merge_age > CHASSIS_MERGE_GROUP_MEMORY_S + sample_dt + 0.000001f) {
            frame->follow->failed = 1U;
            frame->sample->merge_stop_reason = 1U;
            frame->sample->stop_reason = 5U;
            *result = 0U;
            return 1U;
        }
        state->merge_pass_authorized = 1U;
    }

    if (state->merge_pass == 1U && state->merge_direction && pattern->black_count == 0U) {
        state->merge_pending_count = 0U;
        *result = Recover(state, frame, target, sample_dt, 1U, permitted);
        return 1U;
    }

    if (state->curve_policy && state->curve_exit_side && state->merge_pass == 1U &&
        pattern->black_count > 3U && pattern->group_count == 1U) {
        state->curve_center_count = 0U;
        *result = Recover(state, frame, target, sample_dt, 2U, permitted);
        return 1U;
    }

    if (state->merge_pass == 1U && state->merge_direction && !state->curve_exit_side &&
        pattern->group_count == 1U && pattern->black_count >= 3U) {
        if (!state->merge_valid) {
            frame->sample->stop_reason = 7U;
            frame->follow->failed = 1U;
            *result = 0U;
            return 1U;
        }
        if (!state->merge_pass_started) {
            state->merge_pass_correction = fmaxf(-CHASSIS_MERGE_PASS_TURN_RPS,
                fminf(state->merge_trusted_correction, CHASSIS_MERGE_PASS_TURN_RPS));
            state->merge_pass_started = 1U;
        }
        state->merge_pending_count = state->merge_recovering = 0U;
        state->merge_action_valid = 0U;
        state->merge_candidate_center_count = 0U;
        frame->follow->pd.valid = frame->follow->stable_count = frame->follow->center_confirmed = 0U;
        frame->sample->merge_crossing = 1U;
        target->vx = TrialSpeed(state);
        Line_Track_SetCorrection(target, state->merge_pass_correction);
        *result = permitted;
        return 1U;
    }

    return 0U;
}

// 普通多组线图案下按汇合方向和历史偏差挑选候选组。
uint8_t App_Line_Merge_Select(AppLineMergeState *state, const AppLineFrame *frame,
    const LineInput *input, const LinePattern *pattern, float *offset,
    float sample_dt, ChassisSpeed *target, uint8_t permitted, uint8_t *result,
    uint8_t *selected)
{
    if (!state->merge_direction) return 0U;

    // 汇合选组接管，旧方向保护不覆盖选择结果。
    frame->follow->split_turn_active = frame->follow->reverse_count = frame->follow->turn_center_count = 0U;
    const uint8_t accepted = Select_Candidate(state, input, pattern, offset);

    if (!accepted)
        return Hold_Unaccepted(state, frame, sample_dt, target, permitted, result);

    state->merge_recovering = 0U;
    state->merge_candidate_driving = accepted == 2U;
    *selected = 1U;

    if (accepted == 1U) {
        state->merge_action_valid = 0U;
        frame->sample->merge_accepted = 1U;
        state->merge_offset = *offset;
        state->merge_age = state->merge_unclear = 0.0f;
        state->merge_valid = 1U;
    }

    return 0U;
}

// 记录可信循迹偏差、目标转向和汇合阶段诊断。
void App_Line_Merge_Record(AppLineMergeState *state, const AppLineFrame *frame,
                           const ChassisSpeed *target, uint8_t permitted)
{
    if (state->merge_candidate_driving && permitted) {
        state->merge_action_valid = 1U;
        state->merge_action_wz = target->wz;
        state->merge_action_offset = state->merge_pending_offset;
        state->merge_action_age = 0.0f;
    }
    // 仅已实际接受的单个窄组更新进入基准；中线不抹掉最近可靠方向。
    if (permitted && frame->sample->valid && !frame->sample->searching && !state->curve_reference_valid) {
        uint8_t groups=0U, count=0U, previous=0U;
        float sum=0.0f;
        static const float pos[5]={-43,-15,0,15,43};
        for(uint8_t i=0U;i<5U;i++) {
            const uint8_t on=(frame->sample->pattern>>i)&1U;
            if(on && !previous) groups++;
            if(on) { count++; sum+=pos[i]; }
            previous=on;
        }
        if(groups==1U && count<=2U && sum!=0.0f) {
            const int8_t side=sum>0.0f?1:-1;
            if(side!=state->reliable_side || state->reliable_age>0.30f) state->reliable_count=0U;
            state->reliable_side=side; if(state->reliable_count<2U) state->reliable_count++;
            state->reliable_age=0.0f;
        }
    }
    frame->sample->curve_noise_side=state->curve_noise_side;
    frame->sample->curve_noise_count=state->curve_noise_side!=0;
    frame->sample->last_track_side=state->reliable_side;
    frame->sample->curve_reference_valid=state->curve_reference_valid;
    frame->sample->curve_wait_s=state->curve_wait_s;
    frame->sample->curve_entry_side = state->curve_entry_side;
    frame->sample->curve_exit_side = state->curve_exit_side;
    frame->sample->merge_candidate = state->merge_candidate_active;
    frame->sample->merge_candidate_offset = state->merge_pending_offset;
    if (frame->sample->merge_accepted && permitted) state->merge_trusted_correction = target->wz;
    frame->sample->merge_trusted_wz = state->merge_trusted_correction;
    frame->sample->merge_direction = state->merge_direction;
    frame->sample->merge_valid = state->merge_valid;
    frame->sample->merge_offset = state->merge_offset;
    frame->sample->merge_age = state->merge_age;
    frame->sample->merge_recovery_s = state->merge_recover_total_s;
}

// 清空本轮汇合状态。
void App_Line_Merge_Reset(AppLineMergeState *state)
{
    state->curve_entry_side = state->curve_exit_side = 0;
    state->curve_center_count = 0U;
    state->curve_noise_side = 0;
    state->curve_wait_s = 0.0f;
    state->reliable_side=0; state->reliable_count=state->curve_reference_valid=0U; state->reliable_age=1.0f;
    state->merge_pass_started = state->merge_pass_authorized = state->merge_recovering = 0U;
    state->merge_candidate_active = state->merge_candidate_center_count = 0U;
        state->merge_action_valid = 0U;
    state->merge_recover_s = state->merge_recover_total_s = 0.0f;
    state->merge_valid = state->merge_pending_count = 0U;
    state->merge_trusted_correction = state->merge_pending_offset = 0.0f;
    state->merge_candidate_driving = 0U;
    state->merge_action_age = 0.0f;
    state->merge_age = state->merge_unclear = 0.0f;
}
