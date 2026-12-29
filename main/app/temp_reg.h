/**
 * @file temp_reg.h
 * @brief Regulation core API: active profile, PID/PWM control, and status snapshot.
 *
 * All functions are task-safe (internal mutex) and must not be called from ISRs.
 */

#ifndef TEMP_REG_H
#define TEMP_REG_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "regulation_types.h"
#include "pid_autotune.h"

/** @brief Coherent point-in-time snapshot of regulation state. */
typedef struct
{
    bool regulating;
    bool fault_latched;
    char system_error_str[32]; /**< Empty string when healthy. */
    int error_code;            /**< 0 = no error. */
    bool sensor_error;
    float measured_c; /**< NAN when invalid. */
    float target_c;
    uint32_t elapsed_sec; /**< Live while running; last run when stopped. */
    uint32_t total_sec;
    uint32_t remaining_sec;
    uint32_t session_id; /**< Monotonic per-start counter. */
    uint8_t pwm_duty;    /**< Current driven duty [0..100%]. */
} regulation_status_snapshot_t;

/** @brief Fill a coherent status snapshot. Returns false if out is NULL. */
bool regulation_get_status_snapshot(regulation_status_snapshot_t *out);

/** @brief Current target temperature [C]. */
float get_requested_temp(void);

/** @brief Latest valid measured temperature [C], or NAN if unavailable. */
float get_measured_temp(void);

/** @brief Initialize mutex, PID defaults, and load config. Call once before tasks start. */
void init_points(void);

/** @brief Start the temperature measurement task. Call after sensor driver init. */
bool init_temp_measurement(void);

/** @brief Copy the active regulation profile points into dest. */
void get_points(regulation_point_t dest[MAX_POINTS]);

/** @brief Sanitize and install a new active profile (does not persist to NVS). */
void set_points(const regulation_point_t new_points[MAX_POINTS]);

/**
 * @brief Start regulation with the active profile.
 * @return ESP_OK, ESP_ERR_NOT_FOUND (empty profile), or ESP_ERR_INVALID_STATE (no valid sample).
 */
esp_err_t start_regulation(void);

/** @brief Start regulation in Point (0) or Curve (1) mode using config_store values. */
esp_err_t regulation_start_mode(uint8_t mode);

/** @brief Start a bounded open-loop step test at fixed PWM duty. */
esp_err_t regulation_start_step_test(uint8_t duty_percent,
                                     float max_temp_c,
                                     uint32_t max_duration_sec);

/** @return true if an open-loop step test is running. */
bool regulation_is_step_test_active(void);

/** @brief Start on-device relay-feedback autotuning. */
esp_err_t regulation_start_autotune(const pid_autotune_config_t *cfg, bool auto_save);

/** @return true if autotuning is running. */
bool regulation_is_autotune_active(void);

/** @brief Copy the latest autotune result snapshot. */
void regulation_get_autotune_result(pid_autotune_result_t *out);

/** @brief Stop regulation (relay OFF, PID reset) and clear any latched fault. */
void stop_regulation(void);

/** @return true if regulation is currently active. */
bool is_regulation_active(void);

/** @return true if sensor snapshot is invalid or SENSOR_FAULT is latched. */
bool get_sensor_error(void);

/** @brief Current fault string, or NULL when healthy. Prefer regulation_get_status_snapshot(). */
const char *get_system_error(void);

/** @return Numeric error code (0 = none). */
int get_error_code(void);

/** @return Monotonic per-start session ID (0 before first run). */
uint32_t get_session_id(void);

/** @brief Profile timing accessors (elapsed freezes when stopped). */
uint32_t get_elapsed_min(void);
uint32_t get_total_min(void);
uint32_t get_remaining_min(void);
uint32_t get_elapsed_sec(void);
uint32_t get_total_sec(void);
uint32_t get_remaining_sec(void);

/** @brief Execute one regulation tick (called every 100 ms). */
void regulation_tick(void);

/** @brief Set validated PID gains and mirror to config_store RAM. */
void set_pid_gains(float kp, float ki, float kd);

/** @brief Read active PID gains (any output pointer may be NULL). */
void get_pid_gains(float *kp, float *ki, float *kd);

/** @return Last calculated PID output [0..100%]. */
uint8_t get_last_pwm_output(void);

/** @brief Set PWM cycle period [s] (clamped 2..3600; 1% resolution). */
void set_pwm_cycle(uint32_t cycle_sec);

/** @return Active PWM cycle period [s]. */
uint32_t get_pwm_cycle(void);

/** @brief Safety and control parameter accessors (mirror to config_store RAM). */
void set_max_temp_c(float max_temp_c);
float get_max_temp_c(void);
void set_integral_zone_c(float zone_c);
float get_integral_zone_c(void);
void set_soak_wait(bool enabled);
bool get_soak_wait(void);

/** @return Current PWM duty cycle being driven [0..100%]. */
uint8_t get_current_pwm_duty(void);

#endif /* TEMP_REG_H */
