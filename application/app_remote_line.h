#ifndef APP_REMOTE_LINE_H
#define APP_REMOTE_LINE_H
#include <stdint.h>
#include "app_line_frame.h"
#include "app_line_merge.h"

RemoteLineSample App_Remote_Line_GetSample(void);
// 0取消限速；只限制正向速度，不修改转向、停车或找线方向。
void App_Remote_Line_SetSpeedLimit(float speed_mps);
// 汇合窗口：0关闭，+1偏左，-1偏右；出口侧仅用于等距候选。
void App_Remote_Line_SetMergeDirection(int8_t direction);
// 0普通选组，1有界通过，2失败停车；仅由同任务的汇合阶段管理调用。
void App_Remote_Line_SetMergePass(uint8_t state);
void App_Remote_Line_SetCurveMerge(uint8_t enabled);//设置曲线/折线汇合策略。
void App_Remote_Line_SetWideCrossing(uint8_t enabled);//宽黑处理
void App_Remote_Line_SetSecondSegment(uint8_t enabled,float progress_m);
void App_Remote_Line_SetJunction(int8_t side, uint8_t mode);
/// @brief 启用起步分叉选线；side 为 +左、-右、0直行。
enum { ROUTE_START_OFF, ROUTE_START_READY, ROUTE_START_PENDING };
void App_Remote_Line_SetRouteStart(int8_t side, uint8_t mode);
/// @brief 查询分叉动作是否已重新接上单条中线。
uint8_t App_Remote_Line_GetRouteStartDone(void);
/// @brief 查询起点全黑分叉标记是否已触发。
uint8_t App_Remote_Line_GetRouteMarkerSeen(void);

// 遥控循迹试车入口：返回本周期是否允许底盘输出；不直接操作电机。
// 离开模式1才清除失败锁存；失联或互锁禁止出力时立即锁存停车。
uint8_t App_Remote_Line_Update(uint8_t selected, uint8_t permitted, float dt_s);
#endif
