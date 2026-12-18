#include "app_line_route.h"
#include "app_config.h"
#include <math.h>

// 选路动作从第一阶段起点开始，只初始化一次。
void App_Line_Route_Start(AppLineRouteStart *state, int8_t direction)
{
  *state = (AppLineRouteStart){
    .direction = direction > 0 ? 1 : (direction < 0 ? -1 : 0),
    .stage = APP_LINE_ROUTE_WAIT_MARKER
  };
}

static uint8_t Is_Center_Line(const LineInput *input, const LinePattern *pattern)
{
  return pattern->black_count > 0U &&
    pattern->black_count < LINE_SENSOR_COUNT &&
    pattern->group_count == 1U && input->black[2] &&
    !pattern->left_black && !pattern->right_black;
}

// 全黑标记后向目标分支转动，重新接上单条中线后交回普通循迹。
uint8_t App_Line_Route_Update(AppLineRouteStart *state, const LineInput *input,
  const LinePattern *pattern, ChassisSpeed *target)
{
  switch (state->stage)
  {
  case APP_LINE_ROUTE_WAIT_MARKER:
    if (pattern->black_count != LINE_SENSOR_COUNT) return 0U;
    state->stage = APP_LINE_ROUTE_TURN;
    break;
  case APP_LINE_ROUTE_TURN:
    break;
  case APP_LINE_ROUTE_DONE:
  default:
    return 0U;
  }

  if (pattern->black_count < LINE_SENSOR_COUNT)
  {
    if (pattern->black_count == 0U ||
      (state->direction > 0 && (input->black[0] || input->black[1])) ||
      (state->direction < 0 && (input->black[3] || input->black[4])))
      state->branch_seen = 1U;
  }
  if (state->stage == APP_LINE_ROUTE_TURN &&
    (state->direction == 0 || state->branch_seen) && Is_Center_Line(input, pattern))
  {
    state->stage = APP_LINE_ROUTE_DONE;
    state->done = 1U;
    return 0U;
  }

  target->vx = CHASSIS_MERGE_TRIAL_SPEED_MPS;
  target->vy = 0.0f;
  target->wz = state->direction * CHASSIS_MERGE_PASS_TURN_RPS;
  return 1U;
}

// 起点反光和分叉都会出现全黑，先用单条中线确认已经出框。
uint8_t App_Line_Route_Trial(AppLineRouteStart *state, const LineInput *input,
    const LinePattern *pattern, float odo_m, float yaw_rad,
    float dt_s, ChassisSpeed *target)
{
    const uint8_t center = input->black[2] && !input->black[0] && !input->black[4] &&
        pattern->group_count == 1U && pattern->black_count <= 2U;
    if (!state->started)
    {
        state->stage = APP_LINE_ROUTE_FIND;
        state->origin_m = odo_m;
        state->started = 1U;
    }
    state->elapsed_s += dt_s;
    const float travel_m = odo_m - state->origin_m;
    target->vx = ROUTE_START_SPEED_MPS;
    target->vy = 0.0f;
    target->wz = 0.0f;

    switch (state->stage)
    {
    // 出框后连续检测中线，排除起点反光。
    case APP_LINE_ROUTE_FIND:
        if (travel_m >= ROUTE_FIND_MAX_M || state->elapsed_s >= ROUTE_FIND_TIMEOUT_S) break;
        if (travel_m >= ROUTE_CLEAR_START_M && center)
            state->count++;
        else
            state->count = 0U;
        if (state->count < 3U) return 1U;
        state->stage = APP_LINE_ROUTE_WAIT_MARKER;
        state->count = 0U;
        state->elapsed_s = 0.0f;
        *target = (ChassisSpeed){0};
        return 0U;

    // 普通循迹接管，连续全黑时记录分叉里程。
    case APP_LINE_ROUTE_WAIT_MARKER:
        if (state->elapsed_s >= ROUTE_MARKER_TIMEOUT_S) break;
        if (pattern->black_count != LINE_SENSOR_COUNT)
        {
            state->count = 0U;
            *target = (ChassisSpeed){0};
            return 0U;
        }
        state->count++;
        if (state->count >= 2U)
        {
            state->stage = APP_LINE_ROUTE_ADVANCE;
            state->origin_m = odo_m;
            if (state->waiting_digit) *target = (ChassisSpeed){0};
            state->elapsed_s = 0.0f;
            state->count = 0U;
        }
        return 1U;

    case APP_LINE_ROUTE_ADVANCE:
        // 已确认分叉，缺数字时保持零速，不把等待时间算进前移超时。
        if (state->waiting_digit)
        {
            state->elapsed_s = 0.0f;
            *target = (ChassisSpeed){0};
            return 1U;
        }
        // 探头压到横线时，车心还在路口后方。先把车心送到分叉附近。
        if (state->elapsed_s >= ROUTE_ADVANCE_TIMEOUT_S) break;
        if (state->direction == 0)
      
    {
            if (travel_m < ROUTE_STRAIGHT_ADVANCE_M) return 1U;
            state->stage = APP_LINE_ROUTE_ALIGN;
        }
        else
      
    {
            if (travel_m < ROUTE_SENSOR_LEAD_M) return 1U;
            state->stage = APP_LINE_ROUTE_TURN;
        }
        state->yaw_start = yaw_rad;
        state->elapsed_s = 0.0f;
        *target = (ChassisSpeed){0};
        return 1U;

    // 先转过最小角度，再慢转找中线，避免误接旁边的支路。
    case APP_LINE_ROUTE_TURN:
    {
        const float turn_rad = (yaw_rad - state->yaw_start) * state->direction;
        if (!isfinite(turn_rad) || turn_rad >= ROUTE_TURN_MAX_RAD ||
            state->elapsed_s >= ROUTE_TURN_TIMEOUT_S) break;
        *target = (ChassisSpeed){0};
        if (turn_rad >= ROUTE_TURN_MIN_RAD && center)
        {
            state->count++;
            if (state->count >= 2U)
            {
                state->stage = APP_LINE_ROUTE_ALIGN;
                state->elapsed_s = 0.0f;
                state->count = 0U;
            }
        }
        else
        {
            state->count = 0U;
            if (turn_rad < ROUTE_TURN_MIN_RAD)
                target->wz = state->direction * ROUTE_TURN_RPS;
            else
                target->wz = state->direction * ROUTE_ALIGN_RPS;
        }
        return 1U;
    }

    // 单组窄线交给普通循迹纠偏，连续居中后完成选路。
    case APP_LINE_ROUTE_ALIGN:
        if (state->elapsed_s >= ROUTE_ALIGN_TIMEOUT_S) break;
        if (center)
            state->count++;
        else
            state->count = 0U;
        if (state->count >= 3U && state->elapsed_s >= ROUTE_ALIGN_MIN_S)
        {
            state->done = 1U;
            state->stage = APP_LINE_ROUTE_DONE;
        }
        if (pattern->group_count == 1U && pattern->black_count && pattern->black_count <= 2U)
        {
            *target = (ChassisSpeed){0};
            return 0U;
        }
        return 1U;

    case APP_LINE_ROUTE_DONE:
        *target = (ChassisSpeed){0};
        return 0U;
    default:
        break;
    }

    // 超时、角度异常或状态无效时停车。
    state->stage = APP_LINE_ROUTE_FAILED;
    *target = (ChassisSpeed){0};
    return 1U;
}
