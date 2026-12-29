/**
 * @file profile_engine.h
 * @brief Pure profile interpolation and time-proportional PWM helpers (host-testable).
 */

#ifndef PROFILE_ENGINE_H
#define PROFILE_ENGINE_H

#include <stdbool.h>
#include <stdint.h>
#include "regulation_types.h"

#ifdef __cplusplus
extern "C"
{
#endif

    /** @brief Clamp point fields in place and disable zero-duration segments. */
    void profile_sanitise_points(regulation_point_t profile[MAX_POINTS]);

    /** @return Total duration [min] of all enabled segments. */
    uint32_t profile_total_time_min(const regulation_point_t points[MAX_POINTS]);

    /** @return Piecewise-linear target temperature [C] at elapsed_sec (20.0f if empty). */
    float profile_temp_at_sec(const regulation_point_t points[MAX_POINTS], uint32_t elapsed_sec);

    /** @brief Edge-clamp duty percent using step_percent (0 falls back to 5). */
    uint8_t pwm_clamp_duty(uint8_t duty_percent, uint8_t step_percent);

    /** @brief Quantize PID output [0..100%] to 1% integer duty. */
    uint8_t pwm_quantize_duty_1pct(float raw_output);

    /** @return Wrap-safe milliseconds elapsed since cycle_start_ms. */
    uint32_t pwm_elapsed_ms(uint32_t now_ms, uint32_t cycle_start_ms);

    /** @return true when the relay should be ON at time_in_cycle_ms. */
    bool pwm_relay_active_for_duty(uint8_t duty_percent,
                                   uint32_t cycle_ms,
                                   uint32_t time_in_cycle_ms);

#ifdef __cplusplus
}
#endif

#endif /* PROFILE_ENGINE_H */
