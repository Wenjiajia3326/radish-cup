#include "app_line_tunnel.h"
#include "app_config.h"
#include <math.h>
#include <stddef.h>

static uint8_t enabled;                         // 直角回正后允许跨线。
static uint8_t gap_active, gap_done, gap_found, segment_done; // 断线状态、重新见线计数及完成标志。
static float progress_m, gap_elapsed, gap_start_m; // 第二段里程、断线计时和断线起点里程。

// 更新第二段里程；阶段启停时清除上一次断线状态。
void App_Line_Tunnel_SetProgress(uint8_t active, float progress)
{
    if (active != enabled) {
        gap_active = gap_done = gap_found = segment_done = 0U;
        gap_elapsed = 0.0f;
    }
    enabled = active;
    progress_m = progress;
}

// 直角回正后每次全白都跨线，距离从全白当拍起算。
AppLineTunnelResult App_Line_Tunnel_Update(const LinePattern *pattern,
                                           float dt_s,
                                           ChassisSpeed *target)
{
    AppLineTunnelResult result = {0};
    if (!enabled || pattern == NULL || target == NULL ||
        !isfinite(dt_s) || dt_s <= 0.0f) return result;

    // 完成过跨线后才允许终点停车，不限制后续跨线次数。
    if (segment_done || (gap_done && pattern->black_count == LINE_SENSOR_COUNT)) {
        segment_done = 1U;
        gap_active = 0U;
        *target = (ChassisSpeed){0};
        result.handled = 1U;
        return result;
    }

    if (!gap_active && !pattern->black_count) {
        gap_active = 1U;
        gap_found = 0U;
        gap_elapsed = 0.0f;
        gap_start_m = progress_m;
    }

    if (!gap_active) return result;

    *target = (ChassisSpeed){0};
    gap_elapsed += dt_s;
    if (gap_elapsed >= CHASSIS_GAP_TIMEOUT_S ||
        progress_m - gap_start_m >= CHASSIS_SECOND_GAP_MAX_TRAVEL_M) {
        result.handled = 1U;
        result.stop_reason = 16U;
        return result;
    }

    if (pattern->black_count && pattern->black_count < LINE_SENSOR_COUNT)
        gap_found++;
    else
        gap_found = 0U;

    if (gap_found >= CHASSIS_LINE_CONFIRM_COUNT) {
        gap_active = 0U;
        gap_done = 1U;
        result.reacquired = 1U;
        return result;
    }

    target->vx = CHASSIS_GAP_SPEED_MPS;
    result.handled = 1U;
    return result;
}

// 返回断线模块状态快照。
AppLineTunnelStatus App_Line_Tunnel_GetStatus(void)
{
    return (AppLineTunnelStatus){gap_active, gap_done, segment_done};
}
