// 循迹任务：保存路线进度，组织断线跨越，复用已有基础循迹。
#include "app_line_task.h"
#include "app_line_ring.h"
#include "app_config.h"
#include "app_lap_trial.h"
#include "app_chassis_control.h"
#include "app_chassis.h"
#include "app_remote_line.h"
#include "app_vision.h"
#include <math.h>

volatile LineMergeTrialStatus line_merge_trial; // 路线阶段和汇合试跑状态，供调试器读取。
volatile LineHandoffDiagnostic line_handoff_diag; // 汇合到圆环交接处的实时诊断快照。
volatile LineMergeTrialEntry line_merge_trial_log[LINE_MERGE_TRIAL_LOG_SIZE]; // 汇合阶段环形日志。
volatile uint8_t line_merge_trial_freeze; // 置1后冻结普通试跑日志写入。
static uint8_t trial_active, second_origin_valid, merge_origin_valid; // 流程、第二段和汇合里程起点状态。
static uint8_t second_corner_done, second_turn_seen, second_yaw_valid;
static float second_start_yaw, second_center_start_m;

// 调试器读取最近一次停车的持续拍数和解除原因，退出自动后保留。
volatile struct {
    uint32_t stops, hold_ticks, zero_accepted;
    uint8_t stage, lap_stage, color, released_green, mode_exit;
} line_light_diag;

static uint8_t light_waiting; // 红黄灯停车后，保持到有效绿灯放行。
static float trial_previous_odo, trial_pass_start, trial_turn_start, second_start_odo, merge_origin_odo; // 里程累计基准。
static uint32_t trial_sequence, trial_capture_remaining; // 最近采样序号和剩余日志捕获周期。
static void TrialBefore(uint8_t active);
static void TrialAfter(uint8_t permitted);

/* ---- 到达终点后的后退状态机 ---- */
typedef enum
{
    LINE_BACK_IDLE = 0,     /* 不在终点 / 未开始 */
    LINE_BACK_WAIT_STOP,    /* 到终点，先等车停稳 */
    LINE_BACK_MOVING,       /* 正在后退 */
    LINE_BACK_DECEL,        /* 后退结束，等它减速停稳 */
    LINE_BACK_DONE          /* 完全停稳，可以放机械臂了 */
} LineBackState_t;

static LineBackState_t state_back = LINE_BACK_IDLE;     /* 后退状态 */
static uint16_t s_back_ticks;                           /* 已后退拍数 */

enum {
    LINE_MERGE_PASS_NORMAL = 0U,
    LINE_MERGE_PASS_ACTIVE = 1U,
    LINE_MERGE_PASS_FAILED = 2U,
    LINE_PATTERN_CENTER = 4U,
    LINE_PATTERN_CENTER_RIGHT = 6U,
    LINE_PATTERN_CENTER_LEFT = 12U,
    LINE_PATTERN_ALL_BLACK = 31U
};

// 读取最近有效的视觉路线编号；没有有效数字时返回无效路线。
static uint8_t App_Line_Task_SelectRoute(void)
{
  const uint8_t route = App_Vision_GetRoute();

  if (route < LINE_ROUTE_FOLD_LINE || route > LINE_ROUTE_CURVE)
    return VISION_ROUTE_INVALID;

  return route;
}

// 红方路线1左、路线3右；蓝方左右镜像，直角保持直行。
static int8_t App_Line_Task_RouteDirectionForSide(uint8_t route, uint8_t blue_side)
{
  int8_t direction = 0;
  switch (route)
  {
  case LINE_ROUTE_FOLD_LINE:
    direction = 1;
    break;
  case LINE_ROUTE_CURVE:
    direction = -1;
    break;
  case LINE_ROUTE_RIGHT_ANGLE:
  default:
    break;
  }
  return blue_side ? -direction : direction;
}

static int8_t App_Line_Task_RouteDirection(uint8_t route)
{
  return App_Line_Task_RouteDirectionForSide(route, CHASSIS_TRIAL_BLUE_SIDE);
}

// 在圆环阶段启动观察器并更新本拍选线参数。
static uint8_t Trial_RingBefore(float odo)
{
    if (!CHASSIS_LAP_TRIAL_ENABLE || line_merge_trial.stage != LINE_FLOW_STAGE_RING)
        return 0U;

    const ChassisYaw yaw = Chassis_Control_GetYaw();
    if (lap_trial.stage == LAP_TRIAL_IDLE) {
        int8_t entry_reference = 0;
        switch (line_merge_trial.route) {
        case LINE_ROUTE_CURVE:
            entry_reference = -line_merge_trial.handoff_side;
            break;
        case LINE_ROUTE_FOLD_LINE:
            entry_reference = line_merge_trial.handoff_side;
            break;
        case LINE_ROUTE_RIGHT_ANGLE:
        default:
            break;
        }
        if (line_merge_trial.route == LINE_ROUTE_RIGHT_ANGLE || line_merge_trial.handoff_side)
            App_Lap_Trial_Start(odo, yaw.radians, entry_reference);
    }

    if (lap_trial.stage == LAP_TRIAL_HANDOFF) {
        line_merge_trial.stage = LINE_FLOW_STAGE_WAIT_LIGHT;
        second_origin_valid = 0U;
        line_merge_trial.second_m = 0.0f;
        App_Lap_Trial_Reset();
        App_Remote_Line_SetJunction(0, 0);
        App_Remote_Line_SetSpeedLimit(CHASSIS_LIGHT_APPROACH_MPS);
        App_Remote_Line_SetWideCrossing(0U);
        App_Remote_Line_SetCurveMerge(0U);
        App_Remote_Line_SetMergeDirection(0);
        App_Remote_Line_SetMergePass(LINE_MERGE_PASS_NORMAL);
        App_Remote_Line_SetSecondSegment(0U, 0.0f);
        return 1U;
    }

    App_Remote_Line_SetCurveMerge(0U);
    App_Remote_Line_SetMergeDirection(0);
    App_Remote_Line_SetMergePass(!CHASSIS_LAP_OBSERVE_ONLY &&
        lap_trial.stage == LAP_TRIAL_FAILED && lap_trial.turn_side != 0 ?
        LINE_MERGE_PASS_FAILED : LINE_MERGE_PASS_NORMAL);
    App_Lap_Trial_OpenExit(odo, App_Remote_Line_GetSample().searching);

    const uint8_t stage = lap_trial.stage;
    int8_t side = 0;
    uint8_t mode = APP_LINE_RING_MODE_OFF;
    if (!CHASSIS_LAP_OBSERVE_ONLY) {
        switch (stage) {
        case LAP_TRIAL_APPROACH:
            if (lap_trial.reference_side && App_Lap_Trial_InEntryWindow(odo)) {
                side = lap_trial.reference_side;
                mode = APP_LINE_RING_MODE_ENTRY;
            }
            break;
        case LAP_TRIAL_FOLLOW:
            side = lap_trial.turn_side;
            mode = APP_LINE_RING_MODE_FOLLOW;
            break;
        case LAP_TRIAL_EXIT_ARMED:
        case LAP_TRIAL_EXIT:
            side = -lap_trial.turn_side;
            mode = APP_LINE_RING_MODE_EXIT;
            break;
        default:
            break;
        }
    }
    App_Remote_Line_SetWideCrossing(!CHASSIS_LAP_OBSERVE_ONLY &&
        line_merge_trial.route == LINE_ROUTE_CURVE &&
        (stage == LAP_TRIAL_APPROACH || stage == LAP_TRIAL_FOLLOW));
    App_Remote_Line_SetJunction(side, mode);
    const uint8_t slow = stage == LAP_TRIAL_EXIT_ARMED || stage == LAP_TRIAL_EXIT;
    App_Remote_Line_SetSpeedLimit(!CHASSIS_LAP_OBSERVE_ONLY && slow ?
        CHASSIS_LAP_TRIAL_SPEED_MPS : 0.0f);
    return 1U;
}

// 为当前阶段配置曲线/折线汇合策略、方向和速度。
static void Trial_SetMergeConfig(uint8_t route)
{
    const uint8_t in_window =
        line_merge_trial.stage == LINE_FLOW_STAGE_MERGE_OBSERVE ||
        line_merge_trial.stage == LINE_FLOW_STAGE_MERGE_PASS;
    App_Remote_Line_SetCurveMerge(!in_window ? CURVE_MERGE_OFF :
        (route == LINE_ROUTE_CURVE ? CURVE_MERGE_LOCK_ENTRY : CURVE_MERGE_NOISE_FIRST));

    const int8_t merge_dir =
        (route == LINE_ROUTE_CURVE ? CHASSIS_MERGE_ROUTE3_DIRECTION : CHASSIS_MERGE_ROUTE1_DIRECTION) *
        (CHASSIS_TRIAL_BLUE_SIDE ? -1 : 1);
    App_Remote_Line_SetMergeDirection(in_window ? merge_dir : 0);

    switch (line_merge_trial.stage) {
    case LINE_FLOW_STAGE_MERGE_PASS:
        App_Remote_Line_SetMergePass(LINE_MERGE_PASS_ACTIVE);
        break;
    case LINE_FLOW_STAGE_FAILED:
        App_Remote_Line_SetMergePass(LINE_MERGE_PASS_FAILED);
        break;
    default:
        App_Remote_Line_SetMergePass(LINE_MERGE_PASS_NORMAL);
        break;
    }
    const float merge_speed = route == LINE_ROUTE_CURVE ?
        CHASSIS_CURVE_MERGE_SPEED_MPS : CHASSIS_MERGE_TRIAL_SPEED_MPS;
    const float start_speed = !line_merge_trial.route_start_done ? ROUTE_START_SPEED_MPS : 0.0f;
    App_Remote_Line_SetSpeedLimit(line_merge_trial.stage ? merge_speed : start_speed);
}

// 折线、曲线完成汇合或直角到达圆环观察区后，丢弃起点号码牌的灯色。
static void Trial_StartRing(void)
{
    App_Vision_ClearLight();
    line_merge_trial.stage = LINE_FLOW_STAGE_RING;
}

static uint8_t pending_stop_light;

static uint8_t Trial_LightEnabled(void)
{
    // 准备出圈和绕圈期间不停车，确认接到出口线后才响应灯色。
    if (line_merge_trial.stage == LINE_FLOW_STAGE_RING)
        return (lap_trial.stage == LAP_TRIAL_EXIT && lap_trial.exit_line_seen) ||
               lap_trial.stage == LAP_TRIAL_HANDOFF;
    return line_merge_trial.stage == LINE_FLOW_STAGE_WAIT_LIGHT ||
           line_merge_trial.stage == LINE_FLOW_STAGE_SECOND;
}

volatile LineLightEvent line_stop_light;

void App_Line_Task_RecordLight(uint32_t tick_ms, uint8_t light, uint8_t confidence)
{
    // 同一批串口数据即使后面还有其他灯色，也先执行红黄灯停车。
    if (trial_active && Trial_LightEnabled() &&
        (light == VISION_LIGHT_RED || light == VISION_LIGHT_YELLOW))
        pending_stop_light = light;
    line_stop_light = (LineLightEvent){
        tick_ms, lap_trial.exit_m, light, confidence, line_merge_trial.stage,
        lap_trial.stage, lap_trial.exit_line_seen, lap_trial.corner_seen
    };
}

// 到终点后、后退完成前（等停稳 + 后退中）机械臂都要等
uint8_t App_Line_Task_Backing(void)
{
  return (uint8_t)((line_merge_trial.stage == LINE_FLOW_STAGE_DONE) &&
                   (state_back != LINE_BACK_DONE));
}

uint8_t App_Line_Task_Run(uint8_t active, uint8_t permitted, float dt_s)
{
  if (!active) {
    if (light_waiting) line_light_diag.mode_exit = 1U;
    pending_stop_light = 0U;
  }
  if (active && Trial_LightEnabled()) {
    const uint8_t light = App_Vision_GetLight();
    const uint8_t was_waiting = light_waiting;
    const uint8_t stop_color = pending_stop_light ? pending_stop_light : light;
    if (stop_color == VISION_LIGHT_RED || stop_color == VISION_LIGHT_YELLOW) {
      pending_stop_light = 0U;
      light_waiting = 1U;
    } else if (App_Vision_IsOk() && light == VISION_LIGHT_GREEN) {
      if (was_waiting) line_light_diag.released_green = 1U;
      light_waiting = 0U;
      if (line_merge_trial.stage == LINE_FLOW_STAGE_RING) {
        App_Lap_Trial_Reset();
        line_merge_trial.stage = LINE_FLOW_STAGE_WAIT_LIGHT;
      }
    }
    // 等灯时冻结循迹状态和超时计数，跳过后续运动指令。
    if (light_waiting) {
      const ChassisSpeed stopped = {0};
      if (!was_waiting) {
        line_light_diag.stops++;
        line_light_diag.stage = line_merge_trial.stage;
        line_light_diag.lap_stage = lap_trial.stage;
        line_light_diag.color = stop_color;
        line_light_diag.hold_ticks = line_light_diag.zero_accepted = 0U;
        line_light_diag.released_green = line_light_diag.mode_exit = 0U;
      }
      line_light_diag.hold_ticks++;
      const uint8_t accepted = permitted && App_Chassis_SetTarget(&stopped);
      if (accepted) line_light_diag.zero_accepted++;
      return accepted;
    }
  }
#if CHASSIS_MERGE_TRIAL_ENABLE
  TrialBefore(active);
#endif
  // 刚切自动时先等底盘、遥控和机构互锁放行，不把启动等待锁存成循迹失败。
  if (active && !permitted && line_merge_trial.stage == LINE_FLOW_STAGE_FIRST &&
      line_merge_trial.ticks == 0U && line_merge_trial.stop_reason == 0U)
    return 0U;
  uint8_t line_active = active;
  if (active && line_merge_trial.stage == LINE_FLOW_STAGE_DONE)
    line_active = 0U;
  uint8_t result = App_Remote_Line_Update(line_active, permitted, dt_s);

  /* ---- 到终点后的后退：状态机 ---- */
  if (active != 0U)
  {
    if (line_merge_trial.stage == LINE_FLOW_STAGE_DONE)
    {
      ChassisSpeed cmd = {0};

      switch (state_back)
      {
      case LINE_BACK_IDLE:
        /* 刚到终点：进入等停稳 */
        state_back = LINE_BACK_WAIT_STOP;
        s_back_ticks = 0U;
        break;

      case LINE_BACK_WAIT_STOP:
        /* 车还在往前滑（斜坡减速中），必须等它真停稳再后退 */
        if (Chassis_Control_IsStopped(CHASSIS_STOP_WHEEL_RPS) != 0U)
        {
          state_back = LINE_BACK_MOVING;
          s_back_ticks = 0U;
        }
        break;

      case LINE_BACK_MOVING:
        if (s_back_ticks < CHASSIS_DONE_BACK_TICKS)
        {
          s_back_ticks++;
          cmd.vx = CHASSIS_DONE_BACK_SPEED_MPS;
        }
        else
        {
          state_back = LINE_BACK_DECEL;
        }
        break;

      case LINE_BACK_DECEL:
        /* 位移结束，等斜坡把车完全停稳；停稳前不给机械臂放 */
        if (Chassis_Control_IsStopped(CHASSIS_STOP_WHEEL_RPS) != 0U)
        {
          state_back = LINE_BACK_DONE;
        }
        break;

      case LINE_BACK_DONE:
      default:
        break;      /* cmd = 0：停车 */
      }

      if ((permitted != 0U) && (App_Chassis_SetTarget(&cmd) == 0U))
      {
        result = 0U;
      }
    }
    else
    {
      state_back = LINE_BACK_IDLE;
      s_back_ticks = 0U;
    }
  }
#if CHASSIS_MERGE_TRIAL_ENABLE
  TrialAfter(result);
#endif
  return result;
}

// 在本拍循迹控制前更新路线阶段和各阶段的参数开关。
static void TrialBefore(uint8_t active)
{
    App_Remote_Line_SetWideCrossing(0U);
    if (!active) {
        light_waiting = 0U;
        App_Remote_Line_SetSecondSegment(0U,0.0f);
        App_Lap_Trial_Reset();
        App_Remote_Line_SetJunction(0,0);
        App_Remote_Line_SetRouteStart(0, 0U);
        App_Remote_Line_SetCurveMerge(0U);
        App_Remote_Line_SetMergePass(LINE_MERGE_PASS_NORMAL);
        App_Remote_Line_SetMergeDirection(0);
        trial_active = 0U;
        App_Remote_Line_SetSpeedLimit(0.0f);
        return; // 保留上次记录供停止后读取。
    }
    const float odo = Chassis_Control_GetOdometry();
    if (!trial_active) {
        trial_active = 1U;


        second_origin_valid=0U;
        merge_origin_valid = 0U;
        line_merge_trial = (LineMergeTrialStatus){0};
        line_handoff_diag = (LineHandoffDiagnostic){0};
        line_merge_trial.route = VISION_ROUTE_INVALID;
        line_merge_trial.candidate_m = -1.0f;
        line_merge_trial_freeze = 0U;
        trial_capture_remaining = 0U;
        trial_previous_odo = odo;
        trial_sequence = App_Remote_Line_GetSample().sequence;
    }
    // 全黑分叉前允许视觉纠正数字，开始选路后保持方向。
    if (line_merge_trial.route == VISION_ROUTE_INVALID ||
        (!line_merge_trial.route_start_done &&
         !App_Remote_Line_GetRouteMarkerSeen() && !merge_origin_valid)) {
        const uint8_t route = App_Line_Task_SelectRoute();
        if (route != VISION_ROUTE_INVALID)
            line_merge_trial.route = route;
    }
    if (line_merge_trial.route == VISION_ROUTE_INVALID && !line_merge_trial.route_start_done)
        App_Remote_Line_SetRouteStart(0, ROUTE_START_PENDING);
    else if (!line_merge_trial.route_start_done)
        App_Remote_Line_SetRouteStart(
            App_Line_Task_RouteDirection(line_merge_trial.route), ROUTE_START_READY);
    else
        App_Remote_Line_SetRouteStart(0, 0U);
    // 上一拍控制产生的实际前进增量，按上一拍循迹状态归类；不清底盘公共计数。
    const float delta = odo - trial_previous_odo;
    trial_previous_odo = odo;
    if (isfinite(delta) && delta > 0.0f) {
        const RemoteLineSample previous = App_Remote_Line_GetSample();
        line_merge_trial.total_m += delta;
        if (previous.valid && !previous.searching) line_merge_trial.follow_m += delta;
        else line_merge_trial.search_m += delta;
    }
    // 第二段从绿灯放行位置计程。
    line_merge_trial.second_m = second_origin_valid ?
        fmaxf(0.0f, odo - second_start_odo) : 0.0f;
    App_Remote_Line_SetSecondSegment(line_merge_trial.stage == LINE_FLOW_STAGE_SECOND && second_corner_done,
                                    line_merge_trial.second_m);
    if (line_merge_trial.stage == LINE_FLOW_STAGE_FAILED) {
        App_Remote_Line_SetCurveMerge(0U);
        App_Remote_Line_SetJunction(0,0);
        App_Remote_Line_SetMergePass(LINE_MERGE_PASS_FAILED);
        return;
    }
    if (Trial_RingBefore(odo)) return;
    if (line_merge_trial.stage == LINE_FLOW_STAGE_WAIT_LIGHT) {
        App_Remote_Line_SetJunction(0, 0);
        App_Remote_Line_SetCurveMerge(0U);
        App_Remote_Line_SetMergeDirection(0);
        App_Remote_Line_SetMergePass(LINE_MERGE_PASS_NORMAL);
        App_Remote_Line_SetSpeedLimit(CHASSIS_LIGHT_APPROACH_MPS);
        App_Remote_Line_SetSecondSegment(0U, 0.0f);
        if (!App_Vision_IsOk() || App_Vision_GetLight() != VISION_LIGHT_GREEN)
            return;
        line_merge_trial.stage = LINE_FLOW_STAGE_SECOND;
        light_waiting = 0U;
        // 重新记录第二段，保留终点前的探头图案和实际下发目标。
        line_merge_trial_freeze = 0U;
        trial_capture_remaining = 0U;
        second_start_odo = odo;
        second_origin_valid = 1U;
        line_merge_trial.second_m = 0.0f;
        const ChassisYaw yaw = Chassis_Control_GetYaw();
        second_start_yaw = yaw.radians;
        second_yaw_valid = yaw.valid && isfinite(yaw.radians);
        second_corner_done = second_turn_seen = 0U;
        second_center_start_m = -1.0f;
    }
    App_Remote_Line_SetJunction(0,0);
    static const float length[3] = {
        CHASSIS_MERGE_ROUTE1_M,
        CHASSIS_MERGE_ROUTE2_M,
        CHASSIS_MERGE_ROUTE3_M
    };
    const uint8_t route = line_merge_trial.route;
    if (route < LINE_ROUTE_FOLD_LINE || route > LINE_ROUTE_CURVE) {
        App_Remote_Line_SetCurveMerge(0U);
        App_Remote_Line_SetMergePass(LINE_MERGE_PASS_NORMAL);
        App_Remote_Line_SetMergeDirection(0);
        App_Remote_Line_SetSpeedLimit(ROUTE_START_SPEED_MPS);
        return;
    }
    // 绿灯放行后普通循迹，直角回正后才允许跨线。
    if (line_merge_trial.stage == LINE_FLOW_STAGE_SECOND ||
        line_merge_trial.stage == LINE_FLOW_STAGE_DONE) {
        App_Remote_Line_SetCurveMerge(0U);
        App_Remote_Line_SetMergeDirection(0);
        App_Remote_Line_SetMergePass(LINE_MERGE_PASS_NORMAL);
        App_Remote_Line_SetSpeedLimit(0.0f);
        return;
    }

    // 三条路线均从实际全黑分叉计程，不重复加入起步段距离。
    const float progress = merge_origin_valid ?
        fmaxf(0.0f, odo - merge_origin_odo) : 0.0f;
    if (route == LINE_ROUTE_RIGHT_ANGLE) {
        // 直角普通循迹直接通过汇合口，到圆环入口观察范围再启动圆环。
        if(line_merge_trial.route_start_done &&
           progress>=length[1]-CHASSIS_MERGE_PREPARE_AHEAD_M)
            Trial_StartRing();
        App_Remote_Line_SetCurveMerge(0U);
        App_Remote_Line_SetMergeDirection(0);
        App_Remote_Line_SetMergePass(LINE_MERGE_PASS_NORMAL);
        App_Remote_Line_SetSpeedLimit(!line_merge_trial.route_start_done ?
            ROUTE_START_SPEED_MPS : 0.0f);
        return;
    }
    switch (line_merge_trial.stage) {
    case LINE_FLOW_STAGE_FIRST:
        if (line_merge_trial.route_start_done &&
            progress >= length[route-1U] - CHASSIS_MERGE_PREPARE_AHEAD_M -
            CHASSIS_MERGE_EARLY_M + (route == LINE_ROUTE_CURVE ? CHASSIS_CURVE_MERGE_DELAY_M : 0.0f))
            line_merge_trial.stage = LINE_FLOW_STAGE_MERGE_OBSERVE;
        break;
    case LINE_FLOW_STAGE_MERGE_OBSERVE:
        if (progress > length[route-1U] + CHASSIS_MERGE_WINDOW_AFTER_M) {
            line_merge_trial.stage = LINE_FLOW_STAGE_FAILED;
            line_merge_trial.stop_reason = 1U;
        }
        break;
    case LINE_FLOW_STAGE_MERGE_PASS:
        line_merge_trial.pass_m = line_merge_trial.total_m - trial_pass_start;
        break;
    default:
        break;
    }
    // 窗口只限制事件发现；确认后直到完成或失败才退出。
    Trial_SetMergeConfig(route);
}

// 更新汇合/圆环交接诊断快照，供调试器读取停车现场。
static void Record_Handoff(const RemoteLineSample *sample, uint8_t permitted)
{
    line_handoff_diag=(LineHandoffDiagnostic){
        line_merge_trial.stage, line_merge_trial.stop_reason, lap_trial.stage, lap_trial.stop_reason,
        permitted, sample->valid, sample->pattern, sample->searching, CHASSIS_LAP_OBSERVE_ONLY,
        sample->stop_reason,
        sample->target.vx, sample->target.wz, lap_trial.approach_m,
        line_merge_trial.pass_m, line_merge_trial.pass_s
    };
}

// 保存循迹模块提供的汇合方向快照，供阶段判断和调试读取。
static void Trial_RecordMergeSample(const RemoteLineSample *sample)
{
    if (sample->curve_noise_side)
        line_merge_trial.curve_noise_side = sample->curve_noise_side;
    if (sample->curve_noise_count > line_merge_trial.curve_noise_count)
        line_merge_trial.curve_noise_count = sample->curve_noise_count;

    line_merge_trial.curve_reference_valid = sample->curve_reference_valid;
    line_merge_trial.curve_waiting = sample->curve_waiting;
    line_merge_trial.curve_wait_s = sample->curve_wait_s;
    line_merge_trial.curve_entry_side = sample->curve_entry_side;
    line_merge_trial.curve_exit_side = sample->curve_exit_side;
}

// 写入一条普通试跑记录；冻结时只保留实时交接诊断。
static void Trial_RecordLog(const RemoteLineSample *sample)
{
    if (line_merge_trial_freeze) return;

    const uint16_t head = line_merge_trial.head;
    line_merge_trial_log[head] = (LineMergeTrialEntry){
        line_merge_trial.ticks, line_merge_trial.follow_m, line_merge_trial.search_m,
        sample->target.vx, sample->target.wz, sample->pattern,
        line_merge_trial.stage, sample->valid, sample->searching,
        sample->merge_direction, sample->merge_valid, sample->merge_accepted,
        sample->merge_offset, sample->merge_age,
        sample->merge_recovery, sample->merge_recovery_s,
        line_merge_trial.stop_reason, line_merge_trial.seen_black,
        sample->merge_candidate, sample->merge_candidate_offset, sample->merge_trusted_wz
    };
    line_merge_trial.head = (uint16_t)((head + 1U) % LINE_MERGE_TRIAL_LOG_SIZE);
    if (line_merge_trial.count < LINE_MERGE_TRIAL_LOG_SIZE)
        line_merge_trial.count++;
    if (trial_capture_remaining && --trial_capture_remaining == 0U)
        line_merge_trial_freeze = 1U;
}
// 绿灯后按编码器航向变化和重新接线判断直角，不把直角处的全白当断口。
static void Trial_SecondCorner(const RemoteLineSample *sample)
{
    if (second_corner_done) return;
    if (!second_turn_seen) {
        const ChassisYaw yaw = Chassis_Control_GetYaw();
        if (!yaw.valid || !isfinite(yaw.radians)) return;
        if (!second_yaw_valid) {
            second_start_yaw = yaw.radians;
            second_yaw_valid = 1U;
        }
        if (fabsf(yaw.radians - second_start_yaw) < CHASSIS_SECOND_CORNER_RAD)
            return;
        second_turn_seen = 1U;
    }
    // 转弯时探头可能短暂扫过中线，失去居中后重新计程。
    const uint8_t centered = sample->pattern == LINE_PATTERN_CENTER ||
                             sample->pattern == LINE_PATTERN_CENTER_LEFT ||
                             sample->pattern == LINE_PATTERN_CENTER_RIGHT;
    if (!sample->valid || sample->searching || !centered) {
        second_center_start_m = -1.0f;
        return;
    }
    if (second_center_start_m < 0.0f)
        second_center_start_m = line_merge_trial.second_m;
    if (line_merge_trial.second_m - second_center_start_m >= CHASSIS_SECOND_STABLE_M)
        second_corner_done = 1U;
}

// 根据本拍循迹结果推进汇合、圆环和第二段状态，并记录诊断。
static void TrialAfter(uint8_t permitted)
{
    if (!trial_active) return;
    const RemoteLineSample sample = App_Remote_Line_GetSample();
    // 上电模式切换先等待底盘停稳；尚未启动采样不算循迹失败。
    if (!permitted && line_merge_trial.stage == LINE_FLOW_STAGE_FIRST &&
        line_merge_trial.ticks == 0U && sample.stop_reason == 0U &&
        App_Chassis_GetStatus() == CHASSIS_STATUS_STOPPING) {
        Record_Handoff(&sample,permitted);
        return;
    }
    if (!permitted && line_merge_trial.stage != LINE_FLOW_STAGE_DONE) {
        line_merge_trial.stage = LINE_FLOW_STAGE_FAILED;
        line_merge_trial.stop_reason=sample.stop_reason;
    }
    if (sample.sequence == trial_sequence) {
        if (!permitted) line_merge_trial_freeze = 1U;
        Record_Handoff(&sample,permitted);
        return;
    }
    if (!merge_origin_valid && App_Remote_Line_GetRouteMarkerSeen()) {
        merge_origin_odo = Chassis_Control_GetOdometry();
        merge_origin_valid = 1U;
    }
    if (App_Remote_Line_GetRouteStartDone())
        line_merge_trial.route_start_done = 1U;
    // 曲线汇合退出时循迹模块会关闭观察策略；保留已锁定噪音侧供圆环入口判断使用。
    Trial_RecordMergeSample(&sample);
    trial_sequence = sample.sequence;
    line_merge_trial.ticks++;
    if(CHASSIS_LAP_TRIAL_ENABLE && lap_trial.stage!=LAP_TRIAL_IDLE) {
        const ChassisYaw yaw=Chassis_Control_GetYaw();
        const uint8_t had_exit_line = lap_trial.exit_line_seen;
        App_Lap_Trial_Update(sample.pattern,sample.valid,sample.searching,permitted,
                             sample.dt_s,Chassis_Control_GetOdometry(),yaw.radians,yaw.valid);
        // 只清一次，避免环内的灯色和绿灯连续计数带到出口。
        if (!had_exit_line && lap_trial.exit_line_seen)
            App_Vision_ClearLight();
        App_Lap_Trial_Record(sample.pattern);
    }
    if (line_merge_trial.stage == LINE_FLOW_STAGE_MERGE_OBSERVE && permitted &&
        sample.valid && sample.curve_noise_side) {
        line_merge_trial.stage = LINE_FLOW_STAGE_MERGE_PASS;
        line_merge_trial.candidate_m=line_merge_trial.follow_m;
        trial_pass_start=line_merge_trial.total_m;
        trial_capture_remaining=0U;
    }
    // 曲线和折线均有：merge_side = Opposite(noise_side)
    // 曲线：ring_entry_side = Opposite(merge_side) = noise_side
    // 折线：ring_entry_side = merge_side
    if ((line_merge_trial.stage == LINE_FLOW_STAGE_MERGE_OBSERVE ||
         line_merge_trial.stage == LINE_FLOW_STAGE_MERGE_PASS) && !permitted) {
        line_merge_trial.stage = LINE_FLOW_STAGE_FAILED;
        line_merge_trial.stop_reason = sample.merge_stop_reason == 3U ? 7U :
            (sample.merge_stop_reason == 2U ? 4U :
            (sample.merge_stop_reason == 1U ? 5U : 6U));
    }
    if (line_merge_trial.stage == LINE_FLOW_STAGE_MERGE_PASS) {
        if (isfinite(sample.dt_s) && sample.dt_s > 0.0f) line_merge_trial.pass_s += sample.dt_s;
        if (sample.valid && sample.merge_crossing &&
            sample.pattern == LINE_PATTERN_ALL_BLACK)
            line_merge_trial.seen_black = 1U;
        if(sample.curve_exit_side && !line_merge_trial.handoff_side) {
            line_merge_trial.handoff_side=sample.curve_exit_side;
            trial_turn_start=Chassis_Control_GetOdometry();
        }
        line_merge_trial.turn_m=fmaxf(0.0f,Chassis_Control_GetOdometry()-trial_turn_start);
        const uint8_t centered = sample.pattern == LINE_PATTERN_CENTER ||
            sample.pattern == LINE_PATTERN_CENTER_RIGHT ||
            sample.pattern == LINE_PATTERN_CENTER_LEFT;
        if (permitted && sample.valid && sample.curve_exit_side && centered &&
           line_merge_trial.turn_m>=CHASSIS_MERGE_PASS_MIN_M) {
            Trial_StartRing();
            trial_capture_remaining=50U;
        }

    }
    if (line_merge_trial.stage == LINE_FLOW_STAGE_SECOND) {
        if (!permitted) {
            line_merge_trial.stage = LINE_FLOW_STAGE_FAILED;
            line_merge_trial.stop_reason=sample.stop_reason;
        } else if (!second_corner_done) {
            Trial_SecondCorner(&sample);
        } else if (sample.segment_done) {
            line_merge_trial.stage = LINE_FLOW_STAGE_DONE;
        }
    }
    Trial_RecordLog(&sample);
    if (!permitted) line_merge_trial_freeze = 1U;
    Record_Handoff(&sample,permitted);
}

void App_Line_Task_Init(void)
{
    trial_active = 0U;
    pending_stop_light = 0U;
    second_origin_valid = 0U;
    App_Remote_Line_Update(0U, 0U, 0.01f);
    TrialBefore(0U);
}
