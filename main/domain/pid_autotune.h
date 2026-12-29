/**
 * @file pid_autotune.h
 * @brief Astrom-Hagglund relay-feedback PID autotuner (pure C, host-testable).
 */

#ifndef PID_AUTOTUNE_H
#define PID_AUTOTUNE_H

#include <stdbool.h>
#include <stdint.h>

#define PID_AUTOTUNE_MIN_CYCLES 3U
#define PID_AUTOTUNE_MAX_CYCLES 8U

/** @brief Autotuner lifecycle state. */
typedef enum
{
    AUTOTUNE_IDLE = 0,
    AUTOTUNE_RUNNING = 1,
    AUTOTUNE_DONE = 2,
    AUTOTUNE_ABORTED = 3,
} pid_autotune_state_t;

/** @brief Gain calculation rule applied after cycle collection. */
typedef enum
{
    AUTOTUNE_RULE_TYREUS_LUYBEN = 0,
    AUTOTUNE_RULE_NO_OVERSHOOT = 1,
} pid_autotune_rule_t;

/** @brief Relay-feedback autotune configuration. */
typedef struct
{
    float target_c;            /**< Oscillation setpoint [C] */
    float hysteresis_c;        /**< Half-band hysteresis [C] */
    uint8_t output_pct;        /**< Relay ON duty [%] (OFF is 0%) */
    float max_temp_c;          /**< Safety cutoff temperature [C] */
    uint32_t max_duration_sec; /**< Safety timeout [s] */
    uint8_t target_cycles;     /**< Cycles to average (3..8) */
    pid_autotune_rule_t rule;  /**< Tuning rule */
} pid_autotune_config_t;

/** @brief Latest autotune progress, gains, or abort reason. */
typedef struct
{
    pid_autotune_state_t state;
    uint8_t cycles_done;
    uint8_t target_cycles;
    float ku;
    float pu_sec;
    float kp;
    float ki;
    float kd;
    char error[32];
} pid_autotune_result_t;

/** @brief Autotuner runtime state. */
typedef struct
{
    pid_autotune_config_t cfg;
    pid_autotune_state_t state;
    bool relay_on;
    uint32_t start_ms;
    float cycle_min_c;
    float cycle_max_c;
    uint8_t half_cycles;
    uint8_t cycles_done;
    float amp_sum_c;
    float period_sum_s;
    bool have_prev_high_switch;
    uint32_t prev_high_switch_ms;
    pid_autotune_result_t result;
} pid_autotune_t;

/** @brief Reset autotuner state to IDLE. */
void pid_autotune_init(pid_autotune_t *at);

/**
 * @brief Validate config and start relay oscillation.
 * @return true on start, false if arguments or config are invalid.
 */
bool pid_autotune_start(pid_autotune_t *at,
                        const pid_autotune_config_t *cfg,
                        float initial_temp_c,
                        uint32_t now_ms);

/** @brief Stop an active run and record an optional abort reason. */
void pid_autotune_stop(pid_autotune_t *at, const char *reason);

/**
 * @brief Advance autotuner with one fresh temperature reading.
 * @param duty_out Receives 0 or cfg.output_pct while running, else 0.
 * @return Current autotune state.
 */
pid_autotune_state_t pid_autotune_step(pid_autotune_t *at,
                                       float temp_c,
                                       uint32_t now_ms,
                                       uint8_t *duty_out);

/** @brief Copy the latest autotune result snapshot. */
void pid_autotune_get_result(const pid_autotune_t *at, pid_autotune_result_t *out);

#endif /* PID_AUTOTUNE_H */
