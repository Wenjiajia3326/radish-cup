#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "app_config.h"
#include "app_lap_trial.h"
#include "app_line_merge.h"

static void Set_Pattern(LineInput *input, LinePattern *pattern, uint8_t bits)
{
    memset(input, 0, sizeof(*input));
    input->sample_valid = 1U;
    for (uint8_t i = 0U; i < LINE_SENSOR_COUNT; ++i)
        input->black[i] = (uint8_t)((bits >> (LINE_SENSOR_COUNT - 1U - i)) & 1U);
    assert(Line_Analyze(input, pattern));
}

static void Test_Merge_Observation(void)
{
    AppLineMergeDirection state = {0};
    LineInput input;
    LinePattern pattern;

    Set_Pattern(&input, &pattern, 0x10U); /* left noise */
    App_Line_Merge_Observe(&state, &input, 1U, 0U);
    assert(state.noise_side == 1);
    assert(state.entry_side == -1);
    assert(state.exit_side == 0);

    Set_Pattern(&input, &pattern, 0x01U); /* opposite side confirms */
    App_Line_Merge_Observe(&state, &input, 1U, 0U);
    assert(state.exit_side == -1);
}

static void Test_Merge_All_Black_Policy(void)
{
    AppLineMergeDirection curve = {0};
    AppLineMergeDirection polygonal = {0};
    LineInput input;
    LinePattern pattern;

    Set_Pattern(&input, &pattern, 0x10U);
    App_Line_Merge_Observe(&curve, &input, 1U, 0U);
    App_Line_Merge_Observe(&polygonal, &input, 0U, 0U);
    Set_Pattern(&input, &pattern, 0x1FU);
    App_Line_Merge_Observe(&curve, &input, 1U, 1U);
    App_Line_Merge_Observe(&polygonal, &input, 0U, 1U);

    assert(curve.exit_side == -1);
    assert(polygonal.exit_side == 0);
}

static void Test_Merge_Group_Selection_Uses_History(void)
{
    AppLineMergeState state = {0};
    LineTrackState follow = {0};
    RemoteLineSample sample = {0};
    AppLineFrame frame = {&follow, &sample};
    LineInput input;
    LinePattern pattern;
    ChassisSpeed target = {0};
    float offset = 0.0f;
    uint8_t result = 1U, selected = 0U;

    state.merge_direction = 1;
    Set_Pattern(&input, &pattern, 0x0AU);
    (void)App_Line_Merge_Select(&state, &frame, &input, &pattern, &offset,
        0.01f, &target, 1U, &result, &selected);
    assert(selected == 0U); /* no trusted history: do not guess */

    state.merge_valid = 1U;
    state.merge_age = 0.0f;
    state.merge_offset = 0.0f;
    result = selected = 0U;
    (void)App_Line_Merge_Select(&state, &frame, &input, &pattern, &offset,
        0.01f, &target, 1U, &result, &selected);
    assert(selected == 1U);
    assert(offset == 15.0f); /* equal-distance tie follows merge direction */
}

static void Test_Lap_EntryAndExitStages(void)
{
    App_Lap_Trial_Start(1.0f, 0.0f, 1);
    assert(lap_trial.stage == LAP_TRIAL_APPROACH);
    assert(App_Lap_Trial_InEntryWindow(1.0f));

    App_Lap_Trial_Update(0x18U, 1U, 0U, 1U, 0.01f, 1.0f, 0.0f, 0U);
    assert(lap_trial.stage == LAP_TRIAL_FOLLOW);
    assert(lap_trial.turn_side == 1);

    const float exit_ready = CHASSIS_LAP_BODY_LAP_M * CHASSIS_LAP_FULL_MIN_RATIO;
    App_Lap_Trial_Update(0x04U, 1U, 0U, 1U, 0.01f,
        1.0f + exit_ready, 0.0f, 0U);
    assert(lap_trial.stage == LAP_TRIAL_EXIT_ARMED);

    App_Lap_Trial_Update(0x01U, 1U, 0U, 1U, 0.01f,
        1.0f + exit_ready + 0.01f, 0.0f, 0U);
    assert(lap_trial.stage == LAP_TRIAL_EXIT);

    const float exit_clear = CHASSIS_LAP_EXIT_CLEAR_M + 0.01f;
    App_Lap_Trial_Update(0x04U, 1U, 0U, 1U, 0.01f,
        1.0f + exit_ready + 0.01f + exit_clear, 0.0f, 0U);
    assert(lap_trial.stage == LAP_TRIAL_EXIT);
    assert(lap_trial.exit_line_seen == 1U);

    App_Lap_Trial_Update(0x00U, 1U, 0U, 1U, 0.01f,
        1.0f + exit_ready + 0.02f + exit_clear, 0.0f, 0U);
    assert(lap_trial.corner_seen == 1U);
    App_Lap_Trial_Update(0x04U, 1U, 0U, 1U, 0.01f,
        1.0f + exit_ready + 0.03f + exit_clear, 0.0f, 0U);
    assert(lap_trial.stage == LAP_TRIAL_HANDOFF);
}

static void Test_Lap_Approach_InvalidSampleDoesNotFail(void)
{
    App_Lap_Trial_Start(0.0f, 0.0f, -1);
    App_Lap_Trial_Update(0x03U, 0U, 0U, 1U, 0.01f, 0.1f, 0.0f, 0U);
    assert(lap_trial.stage == LAP_TRIAL_APPROACH);
    assert(lap_trial.stop_reason == 0U);
}

int main(void)
{
    Test_Merge_Observation();
    Test_Merge_All_Black_Policy();
    Test_Merge_Group_Selection_Uses_History();
    Test_Lap_EntryAndExitStages();
    Test_Lap_Approach_InvalidSampleDoesNotFail();
    puts("line merge and lap algorithm tests passed");
    return 0;
}
