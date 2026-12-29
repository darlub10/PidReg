/**
 * @file nvm_param.h
 * @brief NVS persistence layer for regulation settings and fault records.
 */

#ifndef NVM_PARAM_H
#define NVM_PARAM_H

#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "temp_reg.h"

#define NVM_CONFIG_BLOB_MAGIC   0x50435247U /* 'PCRG' */
#define NVM_CONFIG_BLOB_VERSION 2U

/** @brief Whole-configuration blob stored under NVS key "cfg_blob". */
typedef struct
{
    uint32_t magic;
    uint16_t version;
    uint16_t reserved;
    regulation_point_t points[MAX_POINTS];
    int32_t point_temp_c;
    int32_t point_time_min;
    uint32_t pwm_cycle_sec;
    float kp;
    float ki;
    float kd;
    float max_temp_c;      /**< Hard safety cutoff [C]. */
    float integral_zone_c; /**< Integral active band [C] (0 = off). */
    uint8_t mode;          /**< 0 = Point, 1 = Curve. */
    uint8_t soak_wait;     /**< 0/1: wait for temp band before soak countdown. */
    uint8_t reserved2[2];
} nvm_config_blob_t;

/** @brief Initialize NVS flash (erases and retries on version/page error). */
esp_err_t nvm_param_init(void);

/** @brief Save PID gains to legacy NVS keys. */
esp_err_t nvm_save_pid(float kp, float ki, float kd);

/** @brief Load PID gains from legacy NVS keys (any pointer may be NULL). */
esp_err_t nvm_load_pid(float *kp, float *ki, float *kd);

/** @brief Save MAX_POINTS regulation points to legacy NVS key. */
esp_err_t nvm_save_points(const regulation_point_t points[]);

/** @brief Load MAX_POINTS regulation points from legacy NVS key. */
esp_err_t nvm_load_points(regulation_point_t points[]);

/** @brief Erase all keys in the parameter NVS namespace. */
esp_err_t nvm_erase_params(void);

/** @brief Save PWM parameters to legacy NVS keys. */
esp_err_t nvm_save_pwm_params(uint32_t pwm_cycle_sec, uint8_t pwm_step_percent);

/** @brief Load PWM parameters from legacy NVS keys (any pointer may be NULL). */
esp_err_t nvm_load_pwm_params(uint32_t *pwm_cycle_sec, uint8_t *pwm_step_percent);

/** @brief Save point-mode setpoint [C] and duration [min] to legacy NVS keys. */
esp_err_t nvm_save_point_params(int temp_setpoint, int time_minutes);

/** @brief Load point-mode parameters from legacy NVS keys (any pointer may be NULL). */
esp_err_t nvm_load_point_params(int *temp_setpoint, int *time_minutes);

/** @brief Save regulation mode (0 = Point, 1 = Curve) to legacy NVS key. */
esp_err_t nvm_save_regulation_mode(uint8_t mode);

/** @brief Load regulation mode from legacy NVS key (pointer may be NULL). */
esp_err_t nvm_load_regulation_mode(uint8_t *mode);

/** @brief Save the versioned configuration blob to NVS. */
esp_err_t nvm_save_config_blob(const nvm_config_blob_t *blob);

/**
 * @brief Load the versioned configuration blob from NVS.
 * @return ESP_OK, ESP_ERR_NVS_NOT_FOUND, or ESP_ERR_INVALID_VERSION on mismatch.
 */
esp_err_t nvm_load_config_blob(nvm_config_blob_t *blob);

/** @brief Persist the last system fault string (max 31 chars) and error code. */
esp_err_t nvm_save_system_fault(const char *code, int32_t error_code);

/** @brief Load the last persisted system fault (outputs may be NULL). */
esp_err_t nvm_load_system_fault(char *code_buf, size_t buf_len, int32_t *error_code);

/** @brief Clear any persisted system fault from NVS (best-effort). */
void nvm_clear_system_fault(void);

#endif /* NVM_PARAM_H */
