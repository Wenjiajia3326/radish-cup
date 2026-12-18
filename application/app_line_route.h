#ifndef APP_LINE_ROUTE_H
#define APP_LINE_ROUTE_H

#include <stdint.h>
#include "line.h"
#include "mecanum.h"

enum {
  APP_LINE_ROUTE_WAIT_MARKER = 0U,
  APP_LINE_ROUTE_TURN = 1U,
  APP_LINE_ROUTE_DONE = 2U,
  APP_LINE_ROUTE_FIND = 3U,
  APP_LINE_ROUTE_ADVANCE,
  APP_LINE_ROUTE_ALIGN,
  APP_LINE_ROUTE_FAILED
};

typedef struct {
  int8_t direction;
  uint8_t stage;
  uint8_t done;
  uint8_t branch_seen;
  uint8_t count, started, waiting_digit;
  float origin_m, yaw_start, elapsed_s;
} AppLineRouteStart;

/// @brief 初始化路线分叉动作，direction 为 +左、-右、0直行。
void App_Line_Route_Start(AppLineRouteStart *state, int8_t direction);
/// @brief 等待全黑分叉并执行选路；返回1表示本拍由选路动作接管。
uint8_t App_Line_Route_Update(AppLineRouteStart *state, const LineInput *input,
  const LinePattern *pattern, ChassisSpeed *target);

/// @brief 起步选路，传入累计前进里程、编码器航向和采样间隔。
uint8_t App_Line_Route_Trial(AppLineRouteStart *state, const LineInput *input,
    const LinePattern *pattern, float odo_m, float yaw_rad,
    float dt_s, ChassisSpeed *target);
#endif
