#include <assert.h>
#include <stdio.h>
#include "app_config.h"
#include "app_chassis.h"
#include "app_chassis_control.h"
#include "app_lap_trial.h"
#include "app_line_task.h"
#include "app_remote_line.h"
#include "app_vision.h"
#include "app_line_tunnel.h"

#include "../../application/app_line_task.c"

static float fake_odo;
static uint8_t fake_light, fake_vision_ok, fake_route, remote_selected;
static uint8_t fake_route_start_done, fake_route_start_enabled;
static uint8_t fake_route_marker_seen;
static int8_t fake_route_start_direction;
static uint8_t second_segment_enabled;
static float second_segment_progress;
static float fake_speed_limit;
static RemoteLineSample fake_sample;
static ChassisSpeed chassis_target;

float Chassis_Control_GetOdometry(void) { return fake_odo; }
ChassisYaw Chassis_Control_GetYaw(void) { return (ChassisYaw){0}; }
ChassisStatus App_Chassis_GetStatus(void) { return CHASSIS_STATUS_IDLE; }
uint8_t App_Chassis_SetTarget(const ChassisSpeed *target)
{
    chassis_target = *target;
    return 1U;
}

RemoteLineSample App_Remote_Line_GetSample(void) { return fake_sample; }
uint8_t App_Remote_Line_Update(uint8_t selected, uint8_t permitted,
                               float dt_s)
{
    (void)dt_s;
    remote_selected = selected;
    if (selected) fake_sample.sequence++;
    return permitted;
}
void App_Remote_Line_SetSpeedLimit(float speed) { fake_speed_limit = speed; }
void App_Remote_Line_SetMergeDirection(int8_t direction) { (void)direction; }
void App_Remote_Line_SetMergePass(uint8_t state) { (void)state; }
void App_Remote_Line_SetCurveMerge(uint8_t policy) { (void)policy; }
void App_Remote_Line_SetWideCrossing(uint8_t enabled) { (void)enabled; }
void App_Remote_Line_SetSecondSegment(uint8_t enabled, float progress)
{
    second_segment_enabled = enabled;
    second_segment_progress = progress;
}
void App_Remote_Line_SetJunction(int8_t side, uint8_t mode)
{ (void)side; (void)mode; }
void App_Remote_Line_SetRouteStart(int8_t side, uint8_t enabled)
{
    fake_route_start_direction = side;
    fake_route_start_enabled = enabled;
}
uint8_t App_Remote_Line_GetRouteStartDone(void) { return fake_route_start_done; }
uint8_t App_Remote_Line_GetRouteMarkerSeen(void) { return fake_route_marker_seen; }

uint8_t App_Vision_GetLight(void) { return fake_light; }
uint8_t App_Vision_GetRoute(void) { return fake_route; }
uint8_t App_Vision_IsOk(void) { return fake_vision_ok; }

static void Test_Ring_Handoff_Waits_For_Green(void)
{
    fake_route = CHASSIS_MERGE_TRIAL_ROUTE;
    App_Line_Task_Init();
    (void)App_Line_Task_Run(1U, 1U, 0.01f);
    assert(line_merge_trial.route == CHASSIS_MERGE_TRIAL_ROUTE);
    assert(line_merge_trial.stage == 0U);
    assert(remote_selected == 1U);

    line_merge_trial.route = 2U;
    line_merge_trial.stage = 4U;
    lap_trial.stage = LAP_TRIAL_HANDOFF;
    (void)App_Line_Task_Run(1U, 1U, 0.01f);

    assert(line_merge_trial.stage == 5U); // waiting for light
    assert(second_segment_enabled == 0U);

    fake_vision_ok = 0U;
    fake_light = VISION_LIGHT_GREEN;
    fake_odo = 0.20f;
    (void)App_Line_Task_Run(1U, 1U, 0.01f);
    assert(line_merge_trial.stage == 5U);
    assert(remote_selected == 1U);
    assert(fake_speed_limit == CHASSIS_LIGHT_APPROACH_MPS);

    fake_vision_ok = 1U;
    fake_light = VISION_LIGHT_RED;
    fake_odo = 0.25f;
    (void)App_Line_Task_Run(1U, 1U, 0.01f);
    assert(line_merge_trial.stage == 5U);
    assert(remote_selected == 0U);
    assert(chassis_target.vx == 0.0f && chassis_target.vy == 0.0f && chassis_target.wz == 0.0f);

    fake_light = VISION_LIGHT_YELLOW;
    fake_odo = 0.28f;
    (void)App_Line_Task_Run(1U, 1U, 0.01f);
    assert(line_merge_trial.stage == 5U);
    assert(chassis_target.vx == 0.0f && chassis_target.vy == 0.0f && chassis_target.wz == 0.0f);

    fake_vision_ok = 0U;
    fake_light = VISION_LIGHT_UNKNOWN;
    for (unsigned i = 0; i < 1000U; ++i)
        (void)App_Line_Task_Run(1U, 1U, 0.01f);
    assert(remote_selected == 0U);
    assert(line_merge_trial.stage == LINE_FLOW_STAGE_WAIT_LIGHT);

    fake_vision_ok = 1U;
    fake_light = VISION_LIGHT_GREEN;
    fake_odo = 0.31f;
    (void)App_Line_Task_Run(1U, 1U, 0.01f);
    assert(line_merge_trial.stage == 6U); // second segment starts on green
    assert(remote_selected == 1U);
    assert(second_segment_enabled == 1U);
    assert(second_segment_progress == 0.0f);
    assert(line_merge_trial.second_m == 0.0f);
}

static void Test_Automatic_Line_Waits_For_Visual_Route(void)
{
    fake_route = VISION_ROUTE_INVALID;
    fake_route_marker_seen = 0U;
    fake_route_start_done = 0U;
    App_Line_Task_Init();
    (void)App_Line_Task_Run(1U, 1U, 0.01f);
    assert(line_merge_trial.route == VISION_ROUTE_INVALID);
    assert(remote_selected == 0U);
    assert(chassis_target.vx == 0.0f && chassis_target.vy == 0.0f && chassis_target.wz == 0.0f);

    fake_route = 3U;
    (void)App_Line_Task_Run(1U, 1U, 0.01f);
    assert(line_merge_trial.route == 3U);
    assert(remote_selected == 1U);
    assert(fake_route_start_enabled == 1U);
    assert(fake_route_start_direction == (CHASSIS_TRIAL_BLUE_SIDE ? 1 : -1));
}

static void Test_Route_Direction_Mirrors_By_Side(void)
{
    assert(App_Line_Task_RouteDirectionForSide(LINE_ROUTE_FOLD_LINE, 0U) == 1);
    assert(App_Line_Task_RouteDirectionForSide(LINE_ROUTE_RIGHT_ANGLE, 0U) == 0);
    assert(App_Line_Task_RouteDirectionForSide(LINE_ROUTE_CURVE, 0U) == -1);
    assert(App_Line_Task_RouteDirectionForSide(LINE_ROUTE_FOLD_LINE, 1U) == -1);
    assert(App_Line_Task_RouteDirectionForSide(LINE_ROUTE_RIGHT_ANGLE, 1U) == 0);
    assert(App_Line_Task_RouteDirectionForSide(LINE_ROUTE_CURVE, 1U) == 1);
}

static void Test_Merge_Distance_Starts_At_Observed_Route_Marker(void)
{
    fake_route = LINE_ROUTE_CURVE;
    fake_route_marker_seen = 0U;
    fake_route_start_done = 0U;
    fake_odo = 5.0f;
    App_Line_Task_Init();
    (void)App_Line_Task_Run(1U, 1U, 0.01f);
    assert(line_merge_trial.stage == LINE_FLOW_STAGE_FIRST);

    fake_route_marker_seen = 1U;
    (void)App_Line_Task_Run(1U, 1U, 0.01f);
    fake_odo = 5.3f;
    (void)App_Line_Task_Run(1U, 1U, 0.01f);
    assert(line_merge_trial.stage == LINE_FLOW_STAGE_FIRST);

    fake_route_start_done = 1U;
    (void)App_Line_Task_Run(1U, 1U, 0.01f);
    fake_odo = 6.20f;
    (void)App_Line_Task_Run(1U, 1U, 0.01f);
    assert(line_merge_trial.stage == LINE_FLOW_STAGE_FIRST);
    fake_odo = 6.3f;
    (void)App_Line_Task_Run(1U, 1U, 0.01f);
    assert(line_merge_trial.stage == LINE_FLOW_STAGE_MERGE_OBSERVE);
}

static void Test_Second_Segment_White_Gap_Uses_Distance_Window(void)
{
    const LinePattern white = {0};
    ChassisSpeed target = {0};
    App_Line_Tunnel_SetProgress(0U, 0.0f);
    App_Line_Tunnel_SetProgress(1U, 0.0f);

    AppLineTunnelResult result = App_Line_Tunnel_Update(&white, 0.01f, &target);
    assert(result.handled == 0U);
    assert(target.vx == 0.0f);

    App_Line_Tunnel_SetProgress(0U, 0.0f);
    App_Line_Tunnel_SetProgress(1U, 0.0f);
    App_Line_Tunnel_SetProgress(1U, CHASSIS_SECOND_GAP_MIN_M);
    target = (ChassisSpeed){0};
    result = App_Line_Tunnel_Update(&white, 0.01f, &target);
    assert(result.handled == 1U);

    const LinePattern reacquired = { .black_count = 1U };
    for (uint8_t i = 0U; i < CHASSIS_LINE_CONFIRM_COUNT; ++i) {
        target = (ChassisSpeed){0};
        result = App_Line_Tunnel_Update(&reacquired, 0.01f, &target);
    }
    assert(App_Line_Tunnel_GetStatus().gap_done == 1U);

    const LinePattern finish = { .black_count = LINE_SENSOR_COUNT };
    target = (ChassisSpeed){0};
    result = App_Line_Tunnel_Update(&finish, 0.01f, &target);
    assert(result.handled == 1U);
    assert(result.stop_reason == 0U);
    assert(App_Line_Tunnel_GetStatus().segment_done == 1U);

    App_Line_Tunnel_SetProgress(0U, 0.0f);
    App_Line_Tunnel_SetProgress(1U, 0.0f);
    App_Line_Tunnel_SetProgress(1U, CHASSIS_SECOND_GAP_MIN_M);
    target = (ChassisSpeed){0};
    result = App_Line_Tunnel_Update(&white, 0.01f, &target);
    assert(result.handled == 1U);
    assert(result.stop_reason == 0U);
    assert(target.vx == CHASSIS_GAP_SPEED_MPS);

    App_Line_Tunnel_SetProgress(1U,
        CHASSIS_SECOND_GAP_MIN_M + CHASSIS_SECOND_GAP_MAX_TRAVEL_M + 0.001f);
    target = (ChassisSpeed){0};
    result = App_Line_Tunnel_Update(&white, 0.01f, &target);
    assert(result.handled == 1U);
    assert(result.stop_reason == 16U);

    App_Line_Tunnel_SetProgress(0U, 0.0f);
    App_Line_Tunnel_SetProgress(1U, CHASSIS_SECOND_GAP_MAX_M + 0.001f);
    target = (ChassisSpeed){0};
    result = App_Line_Tunnel_Update(&white, 0.01f, &target);
    assert(result.handled == 0U);
    assert(target.vx == 0.0f);
}

int main(void)
{
    Test_Automatic_Line_Waits_For_Visual_Route();
    Test_Route_Direction_Mirrors_By_Side();
    Test_Merge_Distance_Starts_At_Observed_Route_Marker();
    Test_Ring_Handoff_Waits_For_Green();
    Test_Second_Segment_White_Gap_Uses_Distance_Window();
    puts("new line task flow tests passed");
    return 0;
}
