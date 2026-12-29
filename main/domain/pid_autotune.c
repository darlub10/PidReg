/**
 * @file pid_autotune.c
 * @brief Astrom-Hagglund relay-feedback PID autotuner implementation.
 */

#include "pid_autotune.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#ifndef M_PI
    #define M_PI 3.14159265358979323846
#endif

#define AUTOTUNE_GAIN_MAX           1000.0f
#define AUTOTUNE_KP_CLAMP           50.0f
#define AUTOTUNE_KI_CLAMP           1.0f
#define AUTOTUNE_KD_CLAMP           200.0f
#define AUTOTUNE_MIN_HYSTERESIS_C   0.1f
#define AUTOTUNE_MIN_OUTPUT_PCT     5U
#define AUTOTUNE_MAX_OUTPUT_PCT     100U
#define AUTOTUNE_MIN_DURATION_SEC   10U
#define AUTOTUNE_MIN_PERIOD_SEC     0.5f
#define AUTOTUNE_MIN_AVG_PU_SEC     0.1f
#define AUTOTUNE_MIN_DENOM          1e-4f
#define AUTOTUNE_WARMUP_HALF_CYCLES 4U

static float clamp_gain(float g)
{
    if (!isfinite(g) || (g < 0.0f))
    {
        return 0.0f;
    }
    if (g > AUTOTUNE_GAIN_MAX)
    {
        return AUTOTUNE_GAIN_MAX;
    }
    return g;
}

static void set_error(pid_autotune_t *at, const char *msg)
{
    const char *text = (msg != NULL) ? msg : "";
    (void)snprintf(at->result.error, sizeof(at->result.error), "%s", text);
}

static void abort_run(pid_autotune_t *at, const char *reason)
{
    at->state = AUTOTUNE_ABORTED;
    at->result.state = AUTOTUNE_ABORTED;
    at->relay_on = false;
    set_error(at, reason);
}

static void finish_with_gains(pid_autotune_t *at)
{
    float avg_amp_c = at->amp_sum_c / (float)at->cycles_done;
    float avg_pu_s = at->period_sum_s / (float)at->cycles_done;
    float h = at->cfg.hysteresis_c;
    float d = 0.5f * (float)at->cfg.output_pct;

    if ((avg_amp_c <= h) || (avg_pu_s <= AUTOTUNE_MIN_AVG_PU_SEC))
    {
        abort_run(at, "oscillation_too_small");
        return;
    }

    float denom = sqrtf((avg_amp_c * avg_amp_c) - (h * h));
    if (!isfinite(denom) || (denom <= AUTOTUNE_MIN_DENOM))
    {
        abort_run(at, "bad_amplitude");
        return;
    }

    float ku = (float)((4.0 * (double)d) / (M_PI * (double)denom));
    float pu = avg_pu_s;
    float kp_raw = 0.0f;
    float ki_raw = 0.0f;
    float kd_raw = 0.0f;

    if (at->cfg.rule == AUTOTUNE_RULE_NO_OVERSHOOT)
    {
        kp_raw = 0.2f * ku;
        ki_raw = (0.4f * ku) / pu;
        kd_raw = 0.066f * ku * pu;
    }
    else
    {
        /* Tyreus-Luyben tuning rule for low overshoot. */
        float ti = 2.2f * pu;
        float td = pu / 6.3f;
        kp_raw = ku / 2.2f;
        ki_raw = kp_raw / ti;
        kd_raw = kp_raw * td;
    }

    /* Scale proportionally to preserve Ti/Td ratios when clamping. */
    float scale = 1.0f;
    if (kp_raw > AUTOTUNE_KP_CLAMP)
    {
        float s = AUTOTUNE_KP_CLAMP / kp_raw;
        if (s < scale)
        {
            scale = s;
        }
    }
    if (ki_raw > AUTOTUNE_KI_CLAMP)
    {
        float s = AUTOTUNE_KI_CLAMP / ki_raw;
        if (s < scale)
        {
            scale = s;
        }
    }
    if (kd_raw > AUTOTUNE_KD_CLAMP)
    {
        float s = AUTOTUNE_KD_CLAMP / kd_raw;
        if (s < scale)
        {
            scale = s;
        }
    }

    at->result.ku = ku;
    at->result.pu_sec = pu;
    at->result.kp = clamp_gain(kp_raw * scale);
    at->result.ki = clamp_gain(ki_raw * scale);
    at->result.kd = clamp_gain(kd_raw * scale);
    at->result.cycles_done = at->cycles_done;
    at->result.state = AUTOTUNE_DONE;
    at->state = AUTOTUNE_DONE;
    at->relay_on = false;
    set_error(at, "");
}

void pid_autotune_init(pid_autotune_t *at)
{
    if (at == NULL)
    {
        return;
    }
    (void)memset(at, 0, sizeof(*at));
    at->state = AUTOTUNE_IDLE;
    at->result.state = AUTOTUNE_IDLE;
}

bool pid_autotune_start(pid_autotune_t *at,
                        const pid_autotune_config_t *cfg,
                        float initial_temp_c,
                        uint32_t now_ms)
{
    if ((at == NULL) || (cfg == NULL))
    {
        return false;
    }

    bool invalid = !isfinite(initial_temp_c) || !isfinite(cfg->target_c) ||
                   !isfinite(cfg->hysteresis_c) || !isfinite(cfg->max_temp_c) ||
                   (cfg->hysteresis_c < AUTOTUNE_MIN_HYSTERESIS_C) ||
                   (cfg->output_pct < AUTOTUNE_MIN_OUTPUT_PCT) ||
                   (cfg->output_pct > AUTOTUNE_MAX_OUTPUT_PCT) ||
                   (cfg->max_duration_sec < AUTOTUNE_MIN_DURATION_SEC) ||
                   (cfg->target_c >= cfg->max_temp_c) || (initial_temp_c >= cfg->max_temp_c);
    if (invalid)
    {
        pid_autotune_init(at);
        abort_run(at, "invalid_config");
        return false;
    }

    uint8_t cycles = cfg->target_cycles;
    if (cycles < PID_AUTOTUNE_MIN_CYCLES)
    {
        cycles = PID_AUTOTUNE_MIN_CYCLES;
    }
    if (cycles > PID_AUTOTUNE_MAX_CYCLES)
    {
        cycles = PID_AUTOTUNE_MAX_CYCLES;
    }

    (void)memset(at, 0, sizeof(*at));
    at->cfg = *cfg;
    at->cfg.target_cycles = cycles;
    at->state = AUTOTUNE_RUNNING;
    at->start_ms = now_ms;
    at->relay_on = (initial_temp_c < (cfg->target_c + cfg->hysteresis_c));
    at->cycle_min_c = initial_temp_c;
    at->cycle_max_c = initial_temp_c;
    at->result.state = AUTOTUNE_RUNNING;
    at->result.target_cycles = cycles;
    return true;
}

void pid_autotune_stop(pid_autotune_t *at, const char *reason)
{
    if (at == NULL)
    {
        return;
    }
    if (at->state == AUTOTUNE_RUNNING)
    {
        const char *msg = ((reason != NULL) && (reason[0] != '\0')) ? reason : "stopped";
        abort_run(at, msg);
    }
    else
    {
        at->relay_on = false;
    }
}

pid_autotune_state_t pid_autotune_step(pid_autotune_t *at,
                                       float temp_c,
                                       uint32_t now_ms,
                                       uint8_t *duty_out)
{
    if (duty_out != NULL)
    {
        *duty_out = 0U;
    }
    if ((at == NULL) || (at->state != AUTOTUNE_RUNNING))
    {
        return (at != NULL) ? at->state : AUTOTUNE_IDLE;
    }
    if (!isfinite(temp_c))
    {
        pid_autotune_stop(at, "sensor_error");
        return at->state;
    }
    if (temp_c >= at->cfg.max_temp_c)
    {
        pid_autotune_stop(at, "over_temp");
        return at->state;
    }

    uint32_t elapsed_sec = (uint32_t)((now_ms - at->start_ms) / 1000U);
    if (elapsed_sec >= at->cfg.max_duration_sec)
    {
        pid_autotune_stop(at, "timeout");
        return at->state;
    }

    if (temp_c < at->cycle_min_c)
    {
        at->cycle_min_c = temp_c;
    }
    if (temp_c > at->cycle_max_c)
    {
        at->cycle_max_c = temp_c;
    }

    float hi = at->cfg.target_c + at->cfg.hysteresis_c;
    float lo = at->cfg.target_c - at->cfg.hysteresis_c;

    if (at->relay_on && (temp_c >= hi))
    {
        at->relay_on = false;
        at->half_cycles++;

        if (at->have_prev_high_switch && (at->half_cycles >= AUTOTUNE_WARMUP_HALF_CYCLES))
        {
            float period_s = (float)(now_ms - at->prev_high_switch_ms) / 1000.0f;
            float amp_c = 0.5f * (at->cycle_max_c - at->cycle_min_c);
            if ((period_s > AUTOTUNE_MIN_PERIOD_SEC) && (amp_c > at->cfg.hysteresis_c))
            {
                at->period_sum_s += period_s;
                at->amp_sum_c += amp_c;
                at->cycles_done++;
                at->result.cycles_done = at->cycles_done;
            }
        }
        at->prev_high_switch_ms = now_ms;
        at->have_prev_high_switch = true;
        at->cycle_min_c = temp_c;
        at->cycle_max_c = temp_c;

        if (at->cycles_done >= at->cfg.target_cycles)
        {
            finish_with_gains(at);
            return at->state;
        }
    }
    else if (!at->relay_on && (temp_c <= lo))
    {
        at->relay_on = true;
        at->half_cycles++;
    }
    else
    {
        /* Hold current relay state inside hysteresis band. */
    }

    if (duty_out != NULL)
    {
        *duty_out = at->relay_on ? at->cfg.output_pct : 0U;
    }
    return at->state;
}

void pid_autotune_get_result(const pid_autotune_t *at, pid_autotune_result_t *out)
{
    if ((at == NULL) || (out == NULL))
    {
        return;
    }
    *out = at->result;
}
