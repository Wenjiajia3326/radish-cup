#include "app_remote_line.h"
#include "app_config.h"
#include "app_chassis.h"
#include "bsp_gray.h"
#include "line.h"
#include "line_follow.h"
#include "app_line_task.h"
#include "app_line_tunnel.h"
#include "app_line_merge.h"
#include "app_line_ring.h"
#include "app_line_route.h"
#include "app_chassis_control.h"
#include <math.h>

static RemoteLineSample line_sample; // 最近一拍探头、目标速度和阶段诊断快照。
static float forward_limit;          // 当前正向速度上限；0表示不限制，单位m/s。
static AppLineRingState ring;        // 圆环阶段的选线方向和转向记忆。
static AppLineRouteStart route_start;
static uint8_t route_start_enabled;
// 设置圆环当前选线侧和阶段模式。
void App_Remote_Line_SetJunction(int8_t side, uint8_t mode)
{
    App_Line_Ring_SetDirection(&ring, side, mode);
}

// 起步分叉动作由路线任务配置；途中更新数字不重置出框里程。
void App_Remote_Line_SetRouteStart(int8_t side, uint8_t mode)
{
  const int8_t direction = side > 0 ? 1 : (side < 0 ? -1 : 0);
  if (mode == ROUTE_START_OFF)
  {
    route_start_enabled = 0U;
    App_Line_Route_Start(&route_start, 0);
    return;
  }
  if (!route_start_enabled)
    App_Line_Route_Start(&route_start, direction);
  route_start.direction = direction;
  route_start.waiting_digit = mode == ROUTE_START_PENDING;
  route_start_enabled = 1U;
}

uint8_t App_Remote_Line_GetRouteStartDone(void)
{
  return route_start.done;
}

uint8_t App_Remote_Line_GetRouteMarkerSeen(void)
{
  return route_start_enabled && (route_start.stage == APP_LINE_ROUTE_ADVANCE ||
    route_start.stage == APP_LINE_ROUTE_TURN || route_start.stage == APP_LINE_ROUTE_ALIGN ||
    route_start.stage == APP_LINE_ROUTE_DONE);
}
// 开关曲线宽黑区域处理。
void App_Remote_Line_SetWideCrossing(uint8_t enabled)
{
    ring.wide_crossing = enabled;
}
// 更新隧道模块的第二段启用状态和累计里程。
void App_Remote_Line_SetSecondSegment(uint8_t enabled,float progress_m)
{
    App_Line_Tunnel_SetProgress(enabled, progress_m);
}
static AppLineMergeState merge; // 汇合方向、候选线组和恢复过程状态。

// 返回当前循迹诊断快照。
RemoteLineSample App_Remote_Line_GetSample(void) { return line_sample; }
// 设置正向速度上限；非法值或非正数表示取消限速。
void App_Remote_Line_SetSpeedLimit(float speed_mps)
{
    forward_limit = isfinite(speed_mps) && speed_mps > 0.0f ? speed_mps : 0.0f;
}
static uint8_t selected_before; // 上一拍是否启用循迹，用于识别进入/退出模式。
static float elapsed;           // 距离下一次灰度采样累计的时间，秒。
static LineTrackState follow;   // 通用循迹控制器的跨拍运行状态。
static AppLineFrame frame = { &follow, &line_sample }; // 辅助路线模块共享的状态上下文。
static const LineTrackConfig follow_config = { // 将 app_config.h 参数装配成通用循迹配置。
    .pd = { CHASSIS_REMOTE_LINE_KP, CHASSIS_REMOTE_LINE_KD,
        CHASSIS_REMOTE_LINE_OFFSET_FILTER_TAU_S, CHASSIS_REMOTE_LINE_D_FILTER_TAU_S,
        CHASSIS_REMOTE_LINE_D_MAX_CONTRIBUTION, CHASSIS_REMOTE_LINE_MAX_TURN_RPS },
    .split_hold_s = CHASSIS_REMOTE_LINE_SPLIT_HOLD_S,
    .center_confidence_hold_s = CHASSIS_REMOTE_LINE_CENTER_CONFIDENCE_HOLD_S,
    .edge_mps = CHASSIS_REMOTE_LINE_EDGE_MPS,
    .forward_mps = CHASSIS_REMOTE_LINE_FORWARD_MPS,
    .kp = CHASSIS_REMOTE_LINE_KP,
    .max_turn_rps = CHASSIS_REMOTE_LINE_MAX_TURN_RPS,
    .memory_min_mm = CHASSIS_REMOTE_LINE_MEMORY_MIN_MM,
    .memory_s = CHASSIS_REMOTE_LINE_MEMORY_S,
    .period_s = CHASSIS_REMOTE_LINE_PERIOD_S,
    .recovery_timeout_s = CHASSIS_REMOTE_LINE_RECOVERY_TIMEOUT_S,
    .search_rps = CHASSIS_REMOTE_LINE_SEARCH_RPS,
    .search_timeout_s = CHASSIS_REMOTE_LINE_SEARCH_TIMEOUT_S,
    .slow_mps = CHASSIS_REMOTE_LINE_SLOW_MPS,
    .stable_count = CHASSIS_REMOTE_LINE_STABLE_COUNT,
    .turn_threshold_rps = CHASSIS_REMOTE_LINE_TURN_THRESHOLD_RPS,
    .unclear_timeout_s = CHASSIS_REMOTE_LINE_UNCLEAR_TIMEOUT_S,
    .white_grace_mps = CHASSIS_REMOTE_LINE_WHITE_GRACE_MPS,
    .white_grace_s = CHASSIS_REMOTE_LINE_WHITE_GRACE_S,
};


// 复位本轮控制状态。
static void Reset(void)
{
    App_Line_Merge_Reset(&merge);
    
    ring.wide_crossing_s = 0.0f;
    line_sample.merge_stop_reason = 0U;
    line_sample.stop_reason = 0U;
    elapsed = 0.0f;
    Line_Track_Reset(&follow, &follow_config);
}
static uint8_t Submit(const ChassisSpeed *target, uint8_t permitted)
{
    ChassisSpeed limited = *target;
    if (forward_limit > 0.0f && limited.vx > forward_limit) limited.vx = forward_limit;
    line_sample.target = limited;
    const AppLineTunnelStatus tunnel = App_Line_Tunnel_GetStatus();
    line_sample.gap_active = tunnel.gap_active;
    line_sample.gap_done = tunnel.gap_done;
    line_sample.segment_done = tunnel.segment_done;
    App_Line_Merge_Record(&merge, &frame, &limited, permitted);
    if (!App_Chassis_SetTarget(&limited)) { line_sample.stop_reason=14U; follow.failed = 1U; return 0U; }
    return permitted;
}

// 每周期只读取一次探头。
static uint8_t ReadLineSample(LineInput *input, LinePattern *pattern,
                              const ChassisSpeed *target)
{
    uint8_t raw[LINE_SENSOR_COUNT];

    line_sample.sequence++;
    line_sample.stop_reason = 0U;
    line_sample.valid = 0U;
    line_sample.searching = 1U;
    line_sample.merge_accepted = 0U;
    line_sample.merge_crossing = 0U;
    line_sample.merge_recovery = 0U;
    line_sample.curve_waiting = 0U;

    if (!BSP_Gray_Read(raw)) {
        line_sample.stop_reason = 3U;
        follow.failed = 1U;
        Submit(target, 0U);
        return 0U;
    }

    for (uint8_t i = 0U; i < LINE_SENSOR_COUNT; ++i)
        input->black[i] = raw[LINE_SENSOR_COUNT - 1U - i];
    input->sample_valid = 1U;

    line_sample.pattern = 0U;
    for (uint8_t i = 0U; i < LINE_SENSOR_COUNT; ++i)
        line_sample.pattern |= (uint8_t)((input->black[i] != 0U) << (4U - i));

    if (!Line_Analyze(input, pattern)) {
        line_sample.stop_reason = 4U;
        follow.failed = 1U;
        Submit(target, 0U);
        return 0U;
    }

    line_sample.valid = 1U;
    return 1U;
}

// 接收隧道阶段结果，更新诊断并提交本拍目标。
// 让隧道断线模块优先处理本拍；未接管时返回0继续普通流程。
static uint8_t UpdateSecondSegment(const LinePattern *pattern, float sample_dt,
                                  ChassisSpeed *target, uint8_t permitted,
                                  uint8_t *result)
{
    const AppLineTunnelResult tunnel = App_Line_Tunnel_Update(pattern, sample_dt, target);
    const AppLineTunnelStatus status = App_Line_Tunnel_GetStatus();
    if (status.gap_active || tunnel.reacquired) line_sample.searching = 0U;
    if (tunnel.reacquired) {
        // 接回黑线后按当前探头重新计算，清除断线前的转向记忆。
        Line_Track_Reset(&follow, &follow_config);
    }
    if (!tunnel.handled) return 0U;
    if (tunnel.stop_reason) {
        follow.failed = 1U;
        line_sample.stop_reason = tunnel.stop_reason;
        permitted = 0U;
    }
    *result = Submit(target, permitted);
    return 1U;
}

// 依次执行已启用的应用阶段，然后调用通用循迹算法。
// 按任务阶段调度隧道、圆环、汇合和普通循迹逻辑。
static uint8_t Update(uint8_t selected, uint8_t permitted, float dt_s)
{
    ChassisSpeed target = {0};
    if (!selected) { selected_before = 0U; Reset(); line_sample.valid = 0U; return permitted; }
    if (!selected_before) {
        Reset();
        selected_before = 1U;
    }
    // 许可丢失、读取异常或找线超时后锁存停车，切出模式再进入才能恢复。
    if (!permitted || !isfinite(dt_s) || dt_s <= 0.0f) { line_sample.stop_reason=1U; follow.failed = 1U; }
    if (merge.merge_pass == 2U) { line_sample.stop_reason=2U; follow.failed = 1U; }
    if (follow.failed) { line_sample.valid = 0U; return Submit(&target, 0U); }
    const ChassisStatus status = App_Chassis_GetStatus();
    if (status != CHASSIS_STATUS_IDLE && status != CHASSIS_STATUS_DONE)
    {
        Reset();
        return 0U;
    }
    elapsed += dt_s;
    if (elapsed + 0.000001f < CHASSIS_REMOTE_LINE_PERIOD_S) return permitted;
    const float sample_dt = elapsed; // 实际采样间隔用于微分和超时。
    elapsed = 0.0f;
    merge.reliable_age=fminf(merge.reliable_age+sample_dt,1.0f);
    merge.merge_action_age = fminf(merge.merge_action_age + sample_dt, 2.0f);
    merge.merge_candidate_driving = 0U;
    merge.merge_age = fminf(merge.merge_age + sample_dt, CHASSIS_MERGE_GROUP_MEMORY_S + 1.0f);
    Line_Track_Tick(&follow, &follow_config, sample_dt);
    line_sample.dt_s = sample_dt;
    LineInput input = {0};
    LinePattern pattern;
    uint8_t helper_result;
    if (!ReadLineSample(&input, &pattern, &target)) return 0U;
    if (route_start_enabled && App_Line_Route_Trial(&route_start, &input, &pattern,
        Chassis_Control_GetOdometry(), Chassis_Control_GetYaw().radians, sample_dt, &target)) {
        if (route_start.stage == APP_LINE_ROUTE_FAILED) {
            line_sample.stop_reason = 19U;
            follow.failed = 1U;
            return Submit(&target, 0U);
        }
        if (route_start.stage == APP_LINE_ROUTE_ADVANCE)
            Line_Track_Reset(&follow, &follow_config);
        line_sample.searching = 0U;
        return Submit(&target, permitted);
    }
    if (UpdateSecondSegment(&pattern, sample_dt, &target, permitted, &helper_result))
        return helper_result;
    App_Line_Ring_Prepare(&ring, &follow, &pattern);
    if (App_Line_Ring_Crossing(&ring, &frame, &pattern, sample_dt,
                              merge.curve_policy, &target, permitted, &helper_result))
        return Submit(&target, helper_result);
    if (App_Line_Merge_UpdateCurve(&merge, &frame, &input, &pattern, sample_dt, &target, permitted, &helper_result))
        return Submit(&target, helper_result);
    if (App_Line_Merge_UpdatePass(&merge, &frame, &pattern, sample_dt, &target, permitted, &helper_result))
        return Submit(&target, helper_result);
    if (pattern.black_count > 0U && pattern.black_count < LINE_SENSOR_COUNT)
    {
        float offset = 0.0f;
        if (!Line_Calc_Five_Offset(&input, &offset)) {
            line_sample.stop_reason=8U;
            follow.failed = 1U;
            return Submit(&target, 0U);
        }
        // 同侧连续两路与反侧孤点同时出现时，先去除孤点对偏差的抵消。
        uint8_t merge_selected = 0U;
        merge_selected = App_Line_Ring_Select(&ring, &follow, &input, &pattern,
                                               line_sample.pattern, &offset);
        if (App_Line_Merge_Select(&merge, &frame, &input, &pattern, &offset,
                                  sample_dt, &target, permitted, &helper_result, &merge_selected))
            return Submit(&target, helper_result);
        const LineTrackOptions options = {
            .group_selected = merge_selected,
            .allow_turn_memory = !merge.merge_direction,
            .speed_scale = ring.mode == APP_LINE_RING_MODE_FOLLOW ? CHASSIS_LAP_FOLLOW_SPEED_SCALE : 1.0f,
        };
        follow.searching = line_sample.searching;
        follow.stop_reason = line_sample.stop_reason;
        const uint8_t allowed = Line_Track_Update(&follow, &follow_config, &input,
            &pattern, offset, sample_dt, &options, &target, permitted);
        line_sample.searching = follow.searching;
        line_sample.stop_reason = follow.stop_reason;
        if (follow.updated && ring.mode &&
            fabsf(follow.last_offset) >= CHASSIS_REMOTE_LINE_MEMORY_MIN_MM)
            ring.turn_memory = follow.last_correction;
        return Submit(&target, allowed);
    }
    else
    {
        merge.merge_pending_count = 0U;
        follow.stop_reason = line_sample.stop_reason;
        const uint8_t allowed = Line_Track_Recover(&follow, &follow_config,
            &pattern, sample_dt, &target, permitted);
        line_sample.stop_reason = follow.stop_reason;
        return Submit(&target, allowed);
    }
    return Submit(&target, permitted);
}

// 两个入口由试车开关互斥调用；切换前必须先以selected=0复位共享状态。
uint8_t App_Remote_Line_Update(uint8_t selected, uint8_t permitted, float dt_s)
{
    return Update(selected, permitted, dt_s);
}

// 设置曲线/折线汇合策略。
void App_Remote_Line_SetCurveMerge(uint8_t policy)
{
    App_Line_Merge_SetPolicy(&merge, policy);
}
// 设置汇合通过或失败状态。
void App_Remote_Line_SetMergePass(uint8_t pass)
{
    App_Line_Merge_SetPass(&merge, pass);
}
// 设置汇合方向记忆。
void App_Remote_Line_SetMergeDirection(int8_t direction)
{
    App_Line_Merge_SetDirection(&merge, direction);
}
