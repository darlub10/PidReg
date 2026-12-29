/**
 * @file config_store.h
 * @brief Owner of persisted configuration (RAM cache + NVS).
 */

#ifndef CONFIG_STORE_H
#define CONFIG_STORE_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "temp_reg.h"

#ifdef __cplusplus
extern "C"
{
#endif

#define CFG_TEMP_MIN_C            REG_TEMP_MIN_C
#define CFG_TEMP_MAX_C            REG_TEMP_MAX_C
#define CFG_POINT_TIME_MAX_MIN    9999
#define CFG_CURVE_TIME_MAX_MIN    REG_CURVE_TIME_MAX_MIN
#define CFG_PWM_CYCLE_MIN_SEC     2U /* 1% duty = 20 ms (1 cycle @ 50 Hz). */
#define CFG_PWM_CYCLE_MAX_SEC     3600U
#define CFG_PWM_CYCLE_DEFAULT_SEC 10U
#define CFG_PID_GAIN_MAX          1000.0f

#define CFG_MAX_TEMP_MIN_C     30.0f
#define CFG_MAX_TEMP_MAX_C     ((float)CFG_TEMP_MAX_C)
#define CFG_MAX_TEMP_DEFAULT_C 150.0f

#define CFG_INTEGRAL_ZONE_MIN_C     0.0f
#define CFG_INTEGRAL_ZONE_MAX_C     200.0f
#define CFG_INTEGRAL_ZONE_DEFAULT_C 15.0f

    /** @brief Initialize NVS and load all parameters into RAM (idempotent). */
    esp_err_t config_store_init(void);

    /** @return true once configuration has been loaded. */
    bool config_store_is_loaded(void);

    /** @brief Copy saved curve profile points into dest. */
    void config_store_get_points(regulation_point_t dest[MAX_POINTS]);

    /** @brief Validate and store curve profile points (optionally persist to NVS). */
    esp_err_t config_store_set_points(const regulation_point_t *points, bool persist);

    /** @brief Saved point-mode target temperature [C]. */
    int config_store_get_point_temp(void);

    /** @brief Saved point-mode duration [min]. */
    int config_store_get_point_time(void);

    /** @brief Validate and store point-mode parameters. */
    esp_err_t config_store_set_point_params(int temp_c, int time_min, bool persist);

    /** @return true if temp_c and time_min are within allowed bounds. */
    bool config_store_validate_point_params(int temp_c, int time_min);

    /** @return 0 = Point mode, 1 = Curve mode. */
    uint8_t config_store_get_mode(void);

    /** @brief Set regulation mode (0 = Point, 1 = Curve). */
    esp_err_t config_store_set_mode(uint8_t mode, bool persist);

    /** @brief Read saved PID gains (any output pointer may be NULL). */
    void config_store_get_pid(float *kp, float *ki, float *kd);

    /** @brief Validate and store PID gains. */
    esp_err_t config_store_set_pid(float kp, float ki, float kd, bool persist);

    /** @return PWM cycle period [s] (resolution fixed at 1%). */
    uint32_t config_store_get_pwm_cycle(void);

    /** @brief Validate and store PWM cycle period [s]. */
    esp_err_t config_store_set_pwm_cycle(uint32_t cycle_sec, bool persist);

    /** @return Safety maximum temperature limit [C]. */
    float config_store_get_max_temp_c(void);

    /** @brief Validate and store safety maximum temperature limit [C]. */
    esp_err_t config_store_set_max_temp_c(float max_temp_c, bool persist);

    /** @return Integral activation band [C]. */
    float config_store_get_integral_zone_c(void);

    /** @brief Validate and store integral activation band [C]. */
    esp_err_t config_store_set_integral_zone_c(float zone_c, bool persist);

    /** @return true if soak-wait is enabled. */
    bool config_store_get_soak_wait(void);

    /** @brief Enable or disable soak-wait behavior. */
    esp_err_t config_store_set_soak_wait(bool enabled, bool persist);

    /** @brief Persist all parameter groups to NVS. */
    esp_err_t config_store_save_all(void);

#ifdef __cplusplus
}
#endif

#endif /* CONFIG_STORE_H */
