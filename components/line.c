#include "line.h"
#include <stddef.h>
#include <math.h>

void Line_Follow_Reset(LineFollowState *state)
{
    if (state == NULL) return;
    *state = (LineFollowState){0};
}

float Line_Follow_CalculateTurn(LineFollowState *state, float offset_mm,
                                float dt_s, const LineFollowConfig *config)
{
    if (state == NULL || config == NULL || !isfinite(offset_mm) ||
        !isfinite(dt_s) || dt_s <= 0.0f)
        return 0.0f;

    const uint8_t was_valid = state->valid;
    if (!was_valid) {
        state->filtered_offset_mm = offset_mm;
        state->filtered_derivative = 0.0f;
    } else {
        const float offset_alpha = dt_s / (config->offset_filter_tau_s + dt_s);
        state->filtered_offset_mm += offset_alpha *
            (offset_mm - state->filtered_offset_mm);//新滤波值 = 旧滤波值 + alpha × (当前偏差 - 旧滤波值)
    }

    const float error = state->filtered_offset_mm;
    float derivative_contribution = 0.0f;
    if (was_valid) {
        const float raw_derivative = (error - state->last_error_mm) / dt_s;
        const float derivative_alpha = dt_s /
            (config->derivative_filter_tau_s + dt_s);
        state->filtered_derivative += derivative_alpha *
            (raw_derivative - state->filtered_derivative);
        derivative_contribution = fmaxf(-config->derivative_limit,
            fminf(config->kd * state->filtered_derivative,
                  config->derivative_limit));// 限制导数贡献在最大值范围内
    }
    state->last_error_mm = error;
    state->valid = 1U;// 标记为有效，下一周期可计算导数。

    const float demand = error * config->kp + derivative_contribution;
    return fmaxf(-config->max_turn_rps,
                 fminf(demand, config->max_turn_rps));// 限制转速在最大值范围内
}

uint8_t Line_Calc_Five_Offset(const LineInput *input, float *offset)
{
    static const float position[5] = {43.0f, 15.0f, 0.0f, -15.0f, -43.0f};
    LinePattern pattern;
    if (offset == NULL || !Line_Analyze(input, &pattern) || pattern.black_count == 0U)
        return 0U;
    float sum = 0.0f;
    for (uint8_t i = 0U; i < 5U; ++i) sum += position[i] * input->black[i];
    *offset = sum / pattern.black_count;
    return 1U;
}

uint8_t Line_Analyze(const LineInput *input, LinePattern *pattern)
{
    LinePattern next = {0};  // 本次统计表，所有成员先清零。
    uint8_t sensor_index;    // 当前检查的探头编号。

    if (input == NULL || pattern == NULL)
    {
        return 0;
    }

    if (input->sample_valid != 1U)
    {
        return 0;
    }

    for (sensor_index = 0U;
         sensor_index < LINE_SENSOR_COUNT;
         sensor_index++)
    {
        // 每路只允许用0、1表示白色和黑色。
        if (input->black[sensor_index] > 1U)
        {
            return 0;
        }

        // 白色不参与黑色统计，直接检查下一个探头。
        if (input->black[sensor_index] == 0U)
        {
            continue;
        }

        next.black_count++;

        // 编号1、2、3属于中间三路。
        if (sensor_index >= 1U && sensor_index <= 3U)
        {
            next.middle_count++;
        }

        // 当前为黑色，且位于开头或前一个为白色，就是新的一组。
        // 编号为0时，||会跳过右侧判断，不会读取前一项。
        if (sensor_index == 0U ||
            input->black[sensor_index - 1U] == 0U)
        {
            next.group_count++;
        }
    }

    next.left_black = input->black[0];
    next.right_black = input->black[LINE_SENSOR_COUNT - 1U];

    // 全部检查成功后，再把完整结果交给调用者。
    *pattern = next;
    return 1;
}

uint8_t Line_Is_Clear(const LinePattern *pattern)
{
    if (pattern == NULL)
    {
        return 0U;
    }

    // 严格确认：外侧全白，中间只有一段由1或2个黑色探头组成的线。
    return (pattern->left_black == 0U &&
            pattern->right_black == 0U &&
            pattern->middle_count > 0U &&
            pattern->middle_count < 3U &&
            pattern->group_count == 1U);
}

uint8_t Line_Has_Middle(const LineInput *input)
{
    uint8_t middle_count;  // 中间三路的黑色数量；输入已由Line_Analyze验证。

    if (input == NULL)
    {
        return 0U;
    }

    middle_count = input->black[1] + input->black[2] + input->black[3];
    // 普通循迹允许外侧同时触发，但中间全白、全黑或分开的101都不可用。
    return (middle_count > 0U && middle_count < 3U &&
            !(input->black[1] != 0U && input->black[2] == 0U &&
              input->black[3] != 0U));
}

uint8_t Line_Calc_Offset(const LineInput *input, float *offset)
{
    // 依据传感器尺寸资料，中间三路横向位置为左15mm、中0、右15mm。
    // 左正右负；中心探头前突，因此这里只是横向偏差的粗略估计。
    static const float middle_position_mm[3] =
    {
        15.0f, 0.0f, -15.0f
    };

    float position_sum_mm = 0.0f;  // 中间黑色探头的位置之和。
    uint8_t black_count = 0U;      // 中间三路中的黑色数量。
    uint8_t sensor_index;          // 当前检查的探头编号。

    if (input == NULL || offset == NULL)
    {
        return 0;
    }

    if (input->sample_valid != 1U)
    {
        return 0;
    }

    // 完整五路数据都应当只包含0或1。
    for (sensor_index = 0U;
         sensor_index < LINE_SENSOR_COUNT;
         sensor_index++)
    {
        if (input->black[sensor_index] > 1U)
        {
            return 0;
        }
    }

    // 只统计编号1、2、3，也就是中间三路。
    for (sensor_index = 1U;
         sensor_index <= 3U;
         sensor_index++)
    {
        if (input->black[sensor_index] == 1U)
        {
            // 探头编号1到3，对应位置数组的下标0到2。
            position_sum_mm += middle_position_mm[sensor_index - 1U];
            black_count++;
        }
    }

    // 中间三路全白时，不能提供普通纠偏所需的偏差。
    if (black_count == 0U)
    {
        return 0;
    }

    *offset = position_sum_mm / (float)black_count;
    return 1;
}

float Line_Calc_Turn(float offset_mm, float kp, float max_turn)
{
    float turn;  // 本次希望底盘转动的角速度，单位rad/s。

    // 偏移越大，要求的转向角速度越大。
    turn = kp * offset_mm;

    // 限制转向速度，避免纠偏过猛。
    if (turn > max_turn)
    {
        turn = max_turn;
    }
    else if (turn < -max_turn)
    {
        turn = -max_turn;
    }

    return turn;
}
