#ifndef APP_LINE_TUNNEL_H
#define APP_LINE_TUNNEL_H

#include <stdint.h>
#include "line.h"
#include "mecanum.h"

typedef struct
{
    uint8_t handled;               // 本拍是否由隧道模块接管处理。
    uint8_t reacquired;            // 本拍是否重新检测到线路。
    uint8_t stop_reason;           // 隧道处理失败原因；0表示正常。
} AppLineTunnelResult;

typedef struct
{
    uint8_t gap_active;            // 当前是否处于断线跨越窗口。
    uint8_t gap_done;              // 是否已成功跨过至少一次断线。
    uint8_t segment_done;          // 第二段路线是否达到完成条件。
} AppLineTunnelStatus;

// 直角回正后启用，里程只用于限制单次跨线距离。
void App_Line_Tunnel_SetProgress(uint8_t enabled, float progress_m);
// 根据当前探头图案更新断线跨越状态；返回本拍处理结果。
AppLineTunnelResult App_Line_Tunnel_Update(const LinePattern *pattern,
                                           float dt_s,
                                           ChassisSpeed *target);
// 读取隧道模块当前状态快照。
AppLineTunnelStatus App_Line_Tunnel_GetStatus(void);

#endif
