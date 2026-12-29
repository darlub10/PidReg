/**
 * @file profile_engine.c
 * @brief Pure profile interpolation/sanitise + PWM window logic.
 * Extracted verbatim from temp_reg.c (see profile_engine.h).
 */

#include "profile_engine.h"

void profile_sanitise_points(regulation_point_t profile[MAX_POINTS])
{
    for (uint8_t i = 0; i < MAX_POINTS; i++)
    {
        profile[i].enabled = profile[i].enabled ? 1 : 0;
        if (profile[i].time_min > REG_CURVE_TIME_MAX_MIN)
        {
            profile[i].time_min = REG_CURVE_TIME_MAX_MIN;
        }
        if (profile[i].enabled && profile[i].time_min == 0)
        {
            profile[i].enabled = 0;
        }
        if (profile[i].start_temp_c < REG_TEMP_MIN_C)
        {
            profile[i].start_temp_c = REG_TEMP_MIN_C;
        }
        else if (profile[i].start_temp_c > REG_TEMP_MAX_C)
        {
            profile[i].start_temp_c = REG_TEMP_MAX_C;
        }
        if (profile[i].end_temp_c < REG_TEMP_MIN_C)
        {
            profile[i].end_temp_c = REG_TEMP_MIN_C;
        }
        else if (profile[i].end_temp_c > REG_TEMP_MAX_C)
        {
            profile[i].end_temp_c = REG_TEMP_MAX_C;
        }
    }
}

uint32_t profile_total_time_min(const regulation_point_t points[MAX_POINTS])
{
    uint32_t total = 0;
    for (uint8_t i = 0; i < MAX_POINTS; i++)
    {
        if (points[i].enabled)
        {
            total += points[i].time_min;
        }
    }
    return total;
}

float profile_temp_at_sec(const regulation_point_t points[MAX_POINTS], uint32_t elapsed_sec)
{
    uint32_t cumulative_sec = 0;
    for (uint8_t i = 0; i < MAX_POINTS; i++)
    {
        if (!points[i].enabled)
        {
            continue;
        }
        uint32_t segment_duration_sec = points[i].time_min * 60u;
        uint32_t segment_end_sec = cumulative_sec + segment_duration_sec;
        if (elapsed_sec < segment_end_sec)
        {
            if (segment_duration_sec == 0)
            {
                return (float)points[i].start_temp_c;
            }
            float progress = (float)(elapsed_sec - cumulative_sec) / (float)segment_duration_sec;
            float temp_diff = (float)(points[i].end_temp_c - points[i].start_temp_c);
            return (float)points[i].start_temp_c + (progress * temp_diff);
        }
        cumulative_sec = segment_end_sec;
    }
    for (int8_t i = MAX_POINTS - 1; i >= 0; i--)
    {
        if (points[i].enabled)
        {
            return (float)points[i].end_temp_c;
        }
    }
    return 20.0f;
}

uint8_t pwm_clamp_duty(uint8_t duty_percent, uint8_t step_percent)
{
    if (duty_percent == 0)
    {
        return 0;
    }
    uint8_t step = step_percent ? step_percent : 5;
    if (duty_percent <= step)
    {
        return step;
    }
    if (duty_percent >= (100 - step))
    {
        return 100;
    }
    return duty_percent;
}

uint8_t pwm_quantize_duty_1pct(float raw_output)
{
    if (raw_output != raw_output || raw_output <= 0.0f) /* NaN or <= 0 */
    {
        return 0;
    }
    if (raw_output >= 100.0f)
    {
        return 100;
    }
    return (uint8_t)(raw_output + 0.5f);
}

uint32_t pwm_elapsed_ms(uint32_t now_ms, uint32_t cycle_start_ms)
{
    return now_ms - cycle_start_ms;
}

bool pwm_relay_active_for_duty(uint8_t duty_percent, uint32_t cycle_ms, uint32_t time_in_cycle_ms)
{
    if (duty_percent == 0)
    {
        return false;
    }
    uint32_t active_duration_ms = ((uint32_t)duty_percent * cycle_ms) / 100;
    return time_in_cycle_ms < active_duration_ms;
}
