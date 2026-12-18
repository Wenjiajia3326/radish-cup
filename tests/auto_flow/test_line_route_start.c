#include <assert.h>
#include <stdio.h>
#include "app_config.h"
#include "app_line_route.h"

static LineInput input;
static LinePattern pattern;

static void Set_All_Black(void)
{
    input = (LineInput){0};
    pattern = (LinePattern){0};
    pattern.black_count = LINE_SENSOR_COUNT;
}

static void Test_Wait_For_All_Black_Then_Turn_Left(void)
{
    AppLineRouteStart state = {0};
    ChassisSpeed target = {0};

    App_Line_Route_Start(&state, 1);
    input = (LineInput){0};
    pattern = (LinePattern){0};
    assert(App_Line_Route_Update(&state, &input, &pattern, &target) == 0U);

    Set_All_Black();
    assert(App_Line_Route_Update(&state, &input, &pattern, &target) == 1U);
    assert(target.vx == CHASSIS_MERGE_TRIAL_SPEED_MPS);
    assert(target.wz == CHASSIS_MERGE_PASS_TURN_RPS);
    assert(state.done == 0U);
}

static void Test_Return_To_Center_Completes_Turn(void)
{
    AppLineRouteStart state = {0};
    ChassisSpeed target = {0};

    App_Line_Route_Start(&state, -1);
    Set_All_Black();
    assert(App_Line_Route_Update(&state, &input, &pattern, &target) == 1U);

    input = (LineInput){0};
    input.black[2] = 1U;
    pattern = (LinePattern){0};
    pattern.black_count = 1U;
    pattern.group_count = 1U;
    assert(App_Line_Route_Update(&state, &input, &pattern, &target) == 1U);
    assert(state.done == 0U);

    input.black[3] = 1U;
    pattern.black_count = 2U;
    pattern.right_black = 1U;
    assert(App_Line_Route_Update(&state, &input, &pattern, &target) == 1U);

    input.black[3] = 0U;
    pattern.black_count = 1U;
    pattern.right_black = 0U;
    assert(App_Line_Route_Update(&state, &input, &pattern, &target) == 0U);
    assert(state.done == 1U);
}

static void Test_Straight_Route_Crosses_Marker_Without_Turn(void)
{
    AppLineRouteStart state = {0};
    ChassisSpeed target = {0};

    App_Line_Route_Start(&state, 0);
    Set_All_Black();
    assert(App_Line_Route_Update(&state, &input, &pattern, &target) == 1U);
    assert(target.vx == CHASSIS_MERGE_TRIAL_SPEED_MPS);
    assert(target.wz == 0.0f);
}

int main(void)
{
    Test_Wait_For_All_Black_Then_Turn_Left();
    Test_Return_To_Center_Completes_Turn();
    Test_Straight_Route_Crosses_Marker_Without_Turn();
    puts("line route start tests passed");
    return 0;
}
