/**
 * @file fake_nvm_param.c
 * @brief In-memory implementation of the config_store-facing nvm_param API.
 * See fake_nvm_param.h. Only functions referenced by config_store.c are
 * implemented; the rest of nvm_param.h stays unlinked (host tests are
 * single-threaded and never call them).
 */

#include "fake_nvm_param.h"

#include <string.h>

static regulation_point_t s_points[MAX_POINTS];
static bool s_points_present;
static int s_point_temp;
static int s_point_time;
static bool s_point_params_present;
static uint8_t s_mode;
static bool s_mode_present;
static float s_kp;
static float s_ki;
static float s_kd;
static bool s_pid_present;
static uint32_t s_pwm_cycle;
static uint8_t s_pwm_step;
static bool s_pwm_present;
static nvm_config_blob_t s_blob;
static bool s_blob_present;
static int s_blob_save_count;

void fake_nvm_reset(void)
{
    memset(s_points, 0, sizeof(s_points));
    s_points_present = false;
    s_point_temp = 0;
    s_point_time = 0;
    s_point_params_present = false;
    s_mode = 0;
    s_mode_present = false;
    s_kp = 0.0f;
    s_ki = 0.0f;
    s_kd = 0.0f;
    s_pid_present = false;
    s_pwm_cycle = 0;
    s_pwm_step = 0;
    s_pwm_present = false;
    memset(&s_blob, 0, sizeof(s_blob));
    s_blob_present = false;
    s_blob_save_count = 0;
}

void fake_nvm_set_legacy_points(const regulation_point_t points[MAX_POINTS])
{
    memcpy(s_points, points, sizeof(s_points));
    s_points_present = true;
}

void fake_nvm_set_legacy_point_params(int temp_c, int time_min)
{
    s_point_temp = temp_c;
    s_point_time = time_min;
    s_point_params_present = true;
}

void fake_nvm_set_legacy_mode(uint8_t mode)
{
    s_mode = mode;
    s_mode_present = true;
}

void fake_nvm_set_legacy_pid(float kp, float ki, float kd)
{
    s_kp = kp;
    s_ki = ki;
    s_kd = kd;
    s_pid_present = true;
}

void fake_nvm_set_legacy_pwm(uint32_t cycle_sec, uint8_t step_percent)
{
    s_pwm_cycle = cycle_sec;
    s_pwm_step = step_percent;
    s_pwm_present = true;
}

void fake_nvm_set_blob_raw(const nvm_config_blob_t *blob)
{
    s_blob = *blob;
    s_blob_present = true;
}

void fake_nvm_set_blob(const nvm_config_blob_t *blob)
{
    nvm_config_blob_t stamped = *blob;
    stamped.magic = NVM_CONFIG_BLOB_MAGIC;
    stamped.version = NVM_CONFIG_BLOB_VERSION;
    stamped.reserved = 0;
    memset(stamped.reserved2, 0, sizeof(stamped.reserved2));
    fake_nvm_set_blob_raw(&stamped);
}

bool fake_nvm_blob_present(void)
{
    return s_blob_present;
}

const nvm_config_blob_t *fake_nvm_blob(void)
{
    return &s_blob;
}

int fake_nvm_blob_save_count(void)
{
    return s_blob_save_count;
}

/* ------------------------------------------------------------------ */
/* nvm_param API used by config_store.c                               */
/* ------------------------------------------------------------------ */

esp_err_t nvm_param_init(void)
{
    return ESP_OK;
}

esp_err_t nvm_load_points(regulation_point_t points[])
{
    if (!s_points_present)
    {
        return ESP_ERR_NVS_NOT_FOUND;
    }
    memcpy(points, s_points, sizeof(s_points));
    return ESP_OK;
}

esp_err_t nvm_save_points(const regulation_point_t points[])
{
    memcpy(s_points, points, sizeof(s_points));
    s_points_present = true;
    return ESP_OK;
}

esp_err_t nvm_load_point_params(int *temp_setpoint, int *time_minutes)
{
    if (!s_point_params_present)
    {
        return ESP_ERR_NVS_NOT_FOUND;
    }
    *temp_setpoint = s_point_temp;
    *time_minutes = s_point_time;
    return ESP_OK;
}

esp_err_t nvm_save_point_params(int temp_setpoint, int time_minutes)
{
    s_point_temp = temp_setpoint;
    s_point_time = time_minutes;
    s_point_params_present = true;
    return ESP_OK;
}

esp_err_t nvm_load_pid(float *kp, float *ki, float *kd)
{
    if (!s_pid_present)
    {
        return ESP_ERR_NVS_NOT_FOUND;
    }
    *kp = s_kp;
    *ki = s_ki;
    *kd = s_kd;
    return ESP_OK;
}

esp_err_t nvm_save_pid(float kp, float ki, float kd)
{
    s_kp = kp;
    s_ki = ki;
    s_kd = kd;
    s_pid_present = true;
    return ESP_OK;
}

esp_err_t nvm_load_pwm_params(uint32_t *pwm_cycle_sec, uint8_t *pwm_step_percent)
{
    if (!s_pwm_present)
    {
        return ESP_ERR_NVS_NOT_FOUND;
    }
    *pwm_cycle_sec = s_pwm_cycle;
    *pwm_step_percent = s_pwm_step;
    return ESP_OK;
}

esp_err_t nvm_save_pwm_params(uint32_t pwm_cycle_sec, uint8_t pwm_step_percent)
{
    s_pwm_cycle = pwm_cycle_sec;
    s_pwm_step = pwm_step_percent;
    s_pwm_present = true;
    return ESP_OK;
}

esp_err_t nvm_load_regulation_mode(uint8_t *mode)
{
    if (!s_mode_present)
    {
        return ESP_ERR_NVS_NOT_FOUND;
    }
    *mode = s_mode;
    return ESP_OK;
}

esp_err_t nvm_save_regulation_mode(uint8_t mode)
{
    s_mode = mode;
    s_mode_present = true;
    return ESP_OK;
}

esp_err_t nvm_save_config_blob(const nvm_config_blob_t *blob)
{
    if (blob == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }
    nvm_config_blob_t stamped = *blob;
    stamped.magic = NVM_CONFIG_BLOB_MAGIC;
    stamped.version = NVM_CONFIG_BLOB_VERSION;
    stamped.reserved = 0;
    memset(stamped.reserved2, 0, sizeof(stamped.reserved2));
    s_blob = stamped;
    s_blob_present = true;
    s_blob_save_count++;
    return ESP_OK;
}

esp_err_t nvm_load_config_blob(nvm_config_blob_t *blob)
{
    if (blob == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_blob_present)
    {
        return ESP_ERR_NVS_NOT_FOUND;
    }
    *blob = s_blob;
    if (blob->magic != NVM_CONFIG_BLOB_MAGIC || blob->version != NVM_CONFIG_BLOB_VERSION)
    {
        return ESP_ERR_INVALID_VERSION;
    }
    return ESP_OK;
}
