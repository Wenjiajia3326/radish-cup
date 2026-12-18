#include "app_lap_trial.h"
#include "app_config.h"
#include <math.h>
volatile LapTrialStatus lap_trial; // 当前圆环识别和绕行状态，供路线任务/调试器读取。
volatile LapTrialEntry lap_trial_log[LAP_TRIAL_LOG_SIZE]; // 圆环阶段环形采样日志。
volatile uint16_t lap_trial_head, lap_trial_count; // 日志写入位置和有效条数。
void App_Lap_Trial_Record(uint8_t pattern)
{
    static uint8_t terminal_recorded;
    if(lap_trial.stage==LAP_TRIAL_IDLE) { terminal_recorded=0U; return; }
    if(terminal_recorded) return;
    lap_trial_log[lap_trial_head]=(LapTrialEntry){lap_trial.total_s,lap_trial.approach_m,
        lap_trial.lap_m,lap_trial.lap_rad,lap_trial.stage,pattern,lap_trial.stop_reason,
        lap_trial.reference_side,lap_trial.entry_side,lap_trial.entry_count};
    lap_trial_head=(lap_trial_head+1U)%LAP_TRIAL_LOG_SIZE;
    if(lap_trial_count<LAP_TRIAL_LOG_SIZE) lap_trial_count++;
    if(lap_trial.stage==LAP_TRIAL_FAILED || lap_trial.stage==LAP_TRIAL_HANDOFF) terminal_recorded=1U;
}
static uint8_t previous_searching; // 上一拍是否处于找线，搜索里程不计入绕环里程。
static float last_odo, start_yaw, exit_start_m, approach_start_m; // 里程/航向累计基准。
// 记录失败原因并切换到失败阶段。
static void Fail(uint8_t why) { lap_trial.stop_reason=why; lap_trial.stage=LAP_TRIAL_FAILED; }
// 清空状态与日志，并复位终止记录标志。
void App_Lap_Trial_Reset(void) { lap_trial=(LapTrialStatus){0}; lap_trial_head=lap_trial_count=0; App_Lap_Trial_Record(0); }
// 设置入口观察起点和方向参考。
void App_Lap_Trial_Start(float odo,float yaw,int8_t side)
{
    App_Lap_Trial_Reset();
    previous_searching=0U;
    approach_start_m=last_odo=odo; start_yaw=yaw; exit_start_m=0;
    lap_trial.reference_side=side>0?1:(side<0?-1:0);
    lap_trial.stage=LAP_TRIAL_APPROACH;
}
uint8_t App_Lap_Trial_InEntryWindow(float odo)
{
    const float distance=odo-approach_start_m;
    return distance>=CHASSIS_LAP_APPROACH_MIN_M && distance<=CHASSIS_LAP_APPROACH_MAX_M;
}
// 在本拍读取探头前开放出口选组，使刚跨入里程窗的10001也选出口侧。
void App_Lap_Trial_OpenExit(float odo,uint8_t searching)
{
    if(lap_trial.stage!=LAP_TRIAL_FOLLOW) return;
    const float progress=lap_trial.lap_m+(searching ? 0.0f : fmaxf(0.0f,odo-last_odo));
    if(progress>=CHASSIS_LAP_BODY_LAP_M*CHASSIS_LAP_FULL_MIN_RATIO)
        lap_trial.stage=LAP_TRIAL_EXIT_ARMED;
}
void App_Lap_Trial_Update(uint8_t bits,uint8_t valid,uint8_t searching,
                          uint8_t permitted,float dt,float odo,float yaw,uint8_t yaw_valid)
{
    switch (lap_trial.stage) {
    case LAP_TRIAL_IDLE:
    case LAP_TRIAL_FAILED:
    case LAP_TRIAL_HANDOFF:
        return;
    default:
        break;
    }
    if(lap_trial.stage==LAP_TRIAL_APPROACH &&
       (!permitted || !valid || !isfinite(dt) || dt<=0 || !isfinite(odo))) {
        // 入口尚未确认：观察数据无效只清连续候选，不能锁停普通循迹。
        lap_trial.entry_count=0U;
        lap_trial.entry_side=0;
        return;
    }
    if(!permitted || !valid || !isfinite(dt) || dt<=0 ||
       !isfinite(odo)) { Fail(1); return; }
    float delta=odo-last_odo; last_odo=odo;
    const uint8_t travelled_searching=previous_searching;
    previous_searching=searching;
    if(delta<0) delta=0; // 不把后退计为绕行进度。
    // 等待入口期间只监视探头，绕行总时间从确认圆环时开始，不让观察器停车。
    if(lap_trial.stage!=LAP_TRIAL_APPROACH) {
        lap_trial.total_s+=dt; lap_trial.phase_s+=dt;
        if(lap_trial.total_s>=CHASSIS_LAP_TRIAL_TOTAL_S) lap_trial.stop_reason=2U; // 估算超时只记录，不打断有线循迹。
    }
    uint8_t groups=0,black=0,prev=0;
    for(unsigned i=0;i<5;i++) { uint8_t on=(bits>>i)&1U; black+=on; if(on&&!prev) groups++; prev=on; }
    const uint8_t center=!searching && groups==1 && black<=2 && (bits&4U) && !(bits&17U);
    const uint8_t outer_edge=lap_trial.turn_side>0 ? (bits&1U) : (bits&16U);
    switch(lap_trial.stage) {
    case LAP_TRIAL_APPROACH: {
        lap_trial.approach_m=odo-approach_start_m;
        int8_t expected=lap_trial.reference_side;

        // 直角自然进环：单侧外点给出入口方向
        if(!expected) {
            if((bits&17U)==16U) lap_trial.entry_side=1;
            if((bits&17U)==1U) lap_trial.entry_side=-1;
            expected=lap_trial.entry_side;
        }

        // 一次有效入口事件：期望侧连续黑点即可确认（不要求单侧）
        if(expected && App_Lap_Trial_InEntryWindow(odo) && !searching &&
           !center && black>=2U && black<5U) {
            const uint8_t side_has_line = expected>0 ? (bits&24U) : (bits&3U);
            if(side_has_line) {
                lap_trial.entry_side=lap_trial.turn_side=expected;
                lap_trial.stage=LAP_TRIAL_FOLLOW;
                start_yaw=yaw_valid ? yaw : NAN;
                exit_start_m=odo;
            }
        }
        return;
    }
    case LAP_TRIAL_FOLLOW:
    case LAP_TRIAL_ENTER:
    case LAP_TRIAL_EXIT_ARMED:
    case LAP_TRIAL_EXIT:
        if(!travelled_searching) lap_trial.lap_m+=delta;
        if(yaw_valid && isfinite(yaw)) {
            if(!isfinite(start_yaw)) start_yaw=yaw;
            lap_trial.lap_rad=(yaw-start_yaw)*lap_trial.turn_side;
        }
        if(lap_trial.stage!=LAP_TRIAL_EXIT &&
           lap_trial.lap_m>CHASSIS_LAP_BODY_LAP_M*CHASSIS_LAP_FULL_MAX_RATIO)
            lap_trial.stop_reason=4U; // 超距保留出口选线。
        break;
    default:
        return;
    }

    switch(lap_trial.stage) {
    case LAP_TRIAL_FOLLOW:
        App_Lap_Trial_OpenExit(odo,searching);
        /* 距离到达后，本拍也允许检查出口外点。 */
        if(lap_trial.stage != LAP_TRIAL_EXIT_ARMED) return;
        /* fall through */
    case LAP_TRIAL_EXIT_ARMED:
        // 刚进入出口窗口：单侧外点出现即触发出圈
        if(outer_edge && black<5U && !searching) {
            lap_trial.stage=LAP_TRIAL_EXIT;
            lap_trial.phase_s=0;
            exit_start_m=odo;
        }
        return;
    case LAP_TRIAL_EXIT:
        lap_trial.exit_m=fmaxf(0.0f,odo-exit_start_m);
        // 出口侧持续出现或居中都重置超时
        if((outer_edge && black<5U && !searching) || center) lap_trial.phase_s=0;
        if(lap_trial.phase_s>=CHASSIS_LAP_EXIT_MAX_S) { Fail(6); return; }
        // 居中且前进足够距离后交回普通循迹
        if(center && lap_trial.exit_m>=CHASSIS_LAP_EXIT_CLEAR_M) {
            if(lap_trial.corner_seen) lap_trial.stage=LAP_TRIAL_HANDOFF;
            else lap_trial.exit_line_seen=1U;
        }
        if(lap_trial.exit_line_seen && bits==0U) lap_trial.corner_seen=1U;
        return;
    default:
        return;
    }
}
