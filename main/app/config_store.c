/**
 * @file config_store.c
 * @brief RAM-owned configuration cache on top of nvm_param (see header).
 */

#include "config_store.h"

#include <math.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "nvm_param.h"
#include "profile_engine.h" /* profile_sanitise_points */

static const char *TAG = "CFG_STORE";

typedef struct
{
    regulation_point_t points[MAX_POINTS];
    int point_temp_c;
    int point_time_min;
    uint8_t mode; /* 0=Point, 1=Curve */
    float kp;
    float ki;
    float kd;
    uint32_t pwm_cycle_sec;
    float max_temp_c;
    float integral_zone_c;
    bool soak_wait;
} config_store_t;

static config_store_t s_cfg;
static bool s_loaded = false;
static SemaphoreHandle_t s_lock = NULL;

static void lock(void)
{
    if (s_lock != NULL)
    {
        xSemaphoreTake(s_lock, portMAX_DELAY);
    }
}

static void unlock(void)
{
    if (s_lock != NULL)
    {
        xSemaphoreGive(s_lock);
    }
}

static bool gains_valid(float kp, float ki, float kd)
{
    const float gains[3] = {kp, ki, kd};
    for (int i = 0; i < 3; i++)
    {
        if (!isfinite(gains[i]) || gains[i] < 0.0f || gains[i] > CFG_PID_GAIN_MAX)
        {
            return false;
        }
    }
    return true;
}

static bool pwm_cycle_valid(uint32_t cycle_sec)
{
    return cycle_sec >= CFG_PWM_CYCLE_MIN_SEC && cycle_sec <= CFG_PWM_CYCLE_MAX_SEC;
}

static bool max_temp_valid(float max_temp_c)
{
    return isfinite(max_temp_c) && max_temp_c >= CFG_MAX_TEMP_MIN_C &&
           max_temp_c <= CFG_MAX_TEMP_MAX_C;
}

static bool integral_zone_valid(float zone_c)
{
    return isfinite(zone_c) && zone_c >= CFG_INTEGRAL_ZONE_MIN_C &&
           zone_c <= CFG_INTEGRAL_ZONE_MAX_C;
}

static void set_defaults(void)
{
    for (uint8_t i = 0; i < MAX_POINTS; i++)
    {
        s_cfg.points[i].enabled = 0;
        s_cfg.points[i].time_min = 0;
        s_cfg.points[i].start_temp_c = 20;
        s_cfg.points[i].end_temp_c = 20;
    }
    s_cfg.point_temp_c = 25;
    s_cfg.point_time_min = 60;
    s_cfg.mode = 1; /* Curve */
    s_cfg.kp = 10.0f;
    s_cfg.ki = 0.0f;
    s_cfg.kd = 0.0f;
    s_cfg.pwm_cycle_sec = CFG_PWM_CYCLE_DEFAULT_SEC;
    s_cfg.max_temp_c = CFG_MAX_TEMP_DEFAULT_C;
    s_cfg.integral_zone_c = CFG_INTEGRAL_ZONE_DEFAULT_C;
    s_cfg.soak_wait = false;
}

static esp_err_t persist_config_blob(void)
{
    nvm_config_blob_t blob;
    memset(&blob, 0, sizeof(blob));
    lock();
    memcpy(blob.points, s_cfg.points, sizeof(blob.points));
    blob.point_temp_c = s_cfg.point_temp_c;
    blob.point_time_min = s_cfg.point_time_min;
    blob.pwm_cycle_sec = s_cfg.pwm_cycle_sec;
    blob.kp = s_cfg.kp;
    blob.ki = s_cfg.ki;
    blob.kd = s_cfg.kd;
    blob.max_temp_c = s_cfg.max_temp_c;
    blob.integral_zone_c = s_cfg.integral_zone_c;
    blob.mode = s_cfg.mode;
    blob.soak_wait = s_cfg.soak_wait ? 1u : 0u;
    unlock();
    return nvm_save_config_blob(&blob);
}

esp_err_t config_store_init(void)
{
    if (s_loaded)
    {
        return ESP_OK;
    }

    if (s_lock == NULL)
    {
        s_lock = xSemaphoreCreateMutex();
        if (s_lock == NULL)
        {
            ESP_LOGE(TAG, "Failed to create config mutex");
            return ESP_ERR_NO_MEM;
        }
    }

    esp_err_t err = nvm_param_init();
    if (err != ESP_OK)
    {
        ESP_LOGW(TAG, "NVS init failed (%s), using defaults", esp_err_to_name(err));
        lock();
        set_defaults();
        s_loaded = true;
        unlock();
        return err;
    }

    lock();
    set_defaults();

    nvm_config_blob_t blob;
    bool blob_loaded = false;
    if (nvm_load_config_blob(&blob) == ESP_OK && blob.mode <= 1 &&
        gains_valid(blob.kp, blob.ki, blob.kd) && pwm_cycle_valid(blob.pwm_cycle_sec) &&
        max_temp_valid(blob.max_temp_c) && integral_zone_valid(blob.integral_zone_c) &&
        config_store_validate_point_params(blob.point_temp_c, blob.point_time_min))
    {
        profile_sanitise_points(blob.points);
        memcpy(s_cfg.points, blob.points, sizeof(s_cfg.points));
        s_cfg.point_temp_c = blob.point_temp_c;
        s_cfg.point_time_min = blob.point_time_min;
        s_cfg.mode = blob.mode;
        s_cfg.kp = blob.kp;
        s_cfg.ki = blob.ki;
        s_cfg.kd = blob.kd;
        s_cfg.pwm_cycle_sec = blob.pwm_cycle_sec;
        s_cfg.max_temp_c = blob.max_temp_c;
        s_cfg.integral_zone_c = blob.integral_zone_c;
        s_cfg.soak_wait = (blob.soak_wait != 0);
        blob_loaded = true;
        ESP_LOGI(TAG, "Config loaded from blob v%u", (unsigned)NVM_CONFIG_BLOB_VERSION);
    }

    if (!blob_loaded)
    {
        regulation_point_t loaded[MAX_POINTS];
        if (nvm_load_points(loaded) == ESP_OK)
        {
            profile_sanitise_points(loaded);
            memcpy(s_cfg.points, loaded, sizeof(s_cfg.points));
        }

        int temp = s_cfg.point_temp_c;
        int time = s_cfg.point_time_min;
        if (nvm_load_point_params(&temp, &time) == ESP_OK &&
            config_store_validate_point_params(temp, time))
        {
            s_cfg.point_temp_c = temp;
            s_cfg.point_time_min = time;
        }

        uint8_t mode = s_cfg.mode;
        if (nvm_load_regulation_mode(&mode) == ESP_OK && mode <= 1)
        {
            s_cfg.mode = mode;
        }

        float kp, ki, kd;
        if (nvm_load_pid(&kp, &ki, &kd) == ESP_OK && gains_valid(kp, ki, kd))
        {
            s_cfg.kp = kp;
            s_cfg.ki = ki;
            s_cfg.kd = kd;
        }

        uint32_t cycle = s_cfg.pwm_cycle_sec;
        if (nvm_load_pwm_params(&cycle, NULL) == ESP_OK && pwm_cycle_valid(cycle))
        {
            s_cfg.pwm_cycle_sec = cycle;
        }
    }
    s_loaded = true;
    unlock();

    ESP_LOGI(TAG,
             "Config loaded: mode=%u point=%dC/%dmin pid=%.2f/%.4f/%.2f pwm=%lus max=%.1fC "
             "izone=%.1fC soak_wait=%u",
             s_cfg.mode,
             s_cfg.point_temp_c,
             s_cfg.point_time_min,
             (double)s_cfg.kp,
             (double)s_cfg.ki,
             (double)s_cfg.kd,
             (unsigned long)s_cfg.pwm_cycle_sec,
             (double)s_cfg.max_temp_c,
             (double)s_cfg.integral_zone_c,
             s_cfg.soak_wait ? 1u : 0u);
    return ESP_OK;
}

bool config_store_is_loaded(void)
{
    return s_loaded;
}

void config_store_get_points(regulation_point_t dest[MAX_POINTS])
{
    if (dest == NULL)
    {
        return;
    }
    lock();
    memcpy(dest, s_cfg.points, sizeof(s_cfg.points));
    unlock();
}

esp_err_t config_store_set_points(const regulation_point_t *points, bool persist)
{
    if (points == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }
    regulation_point_t copy[MAX_POINTS];
    memcpy(copy, points, sizeof(copy));
    profile_sanitise_points(copy);
    lock();
    memcpy(s_cfg.points, copy, sizeof(s_cfg.points));
    unlock();
    if (persist)
    {
        return persist_config_blob();
    }
    return ESP_OK;
}

int config_store_get_point_temp(void)
{
    lock();
    int value = s_cfg.point_temp_c;
    unlock();
    return value;
}

int config_store_get_point_time(void)
{
    lock();
    int value = s_cfg.point_time_min;
    unlock();
    return value;
}

bool config_store_validate_point_params(int temp_c, int time_min)
{
    return temp_c >= CFG_TEMP_MIN_C && temp_c <= CFG_TEMP_MAX_C && time_min >= 0 &&
           time_min <= CFG_POINT_TIME_MAX_MIN;
}

esp_err_t config_store_set_point_params(int temp_c, int time_min, bool persist)
{
    if (!config_store_validate_point_params(temp_c, time_min))
    {
        return ESP_ERR_INVALID_ARG;
    }
    lock();
    s_cfg.point_temp_c = temp_c;
    s_cfg.point_time_min = time_min;
    unlock();
    if (persist)
    {
        return persist_config_blob();
    }
    return ESP_OK;
}

uint8_t config_store_get_mode(void)
{
    lock();
    uint8_t value = s_cfg.mode;
    unlock();
    return value;
}

esp_err_t config_store_set_mode(uint8_t mode, bool persist)
{
    if (mode > 1)
    {
        return ESP_ERR_INVALID_ARG;
    }
    lock();
    s_cfg.mode = mode;
    unlock();
    if (persist)
    {
        return persist_config_blob();
    }
    return ESP_OK;
}

void config_store_get_pid(float *kp, float *ki, float *kd)
{
    lock();
    if (kp != NULL)
    {
        *kp = s_cfg.kp;
    }
    if (ki != NULL)
    {
        *ki = s_cfg.ki;
    }
    if (kd != NULL)
    {
        *kd = s_cfg.kd;
    }
    unlock();
}

esp_err_t config_store_set_pid(float kp, float ki, float kd, bool persist)
{
    if (!gains_valid(kp, ki, kd))
    {
        ESP_LOGW(
            TAG, "Rejecting invalid PID gains %.3f/%.3f/%.3f", (double)kp, (double)ki, (double)kd);
        return ESP_ERR_INVALID_ARG;
    }
    lock();
    s_cfg.kp = kp;
    s_cfg.ki = ki;
    s_cfg.kd = kd;
    unlock();
    if (persist)
    {
        return persist_config_blob();
    }
    return ESP_OK;
}

uint32_t config_store_get_pwm_cycle(void)
{
    lock();
    uint32_t value = s_cfg.pwm_cycle_sec;
    unlock();
    return value;
}

esp_err_t config_store_set_pwm_cycle(uint32_t cycle_sec, bool persist)
{
    if (!pwm_cycle_valid(cycle_sec))
    {
        return ESP_ERR_INVALID_ARG;
    }
    lock();
    s_cfg.pwm_cycle_sec = cycle_sec;
    unlock();
    if (persist)
    {
        return persist_config_blob();
    }
    return ESP_OK;
}

float config_store_get_max_temp_c(void)
{
    lock();
    float value = s_cfg.max_temp_c;
    unlock();
    return value;
}

esp_err_t config_store_set_max_temp_c(float max_temp_c, bool persist)
{
    if (!max_temp_valid(max_temp_c))
    {
        return ESP_ERR_INVALID_ARG;
    }
    lock();
    s_cfg.max_temp_c = max_temp_c;
    unlock();
    if (persist)
    {
        return persist_config_blob();
    }
    return ESP_OK;
}

float config_store_get_integral_zone_c(void)
{
    lock();
    float value = s_cfg.integral_zone_c;
    unlock();
    return value;
}

esp_err_t config_store_set_integral_zone_c(float zone_c, bool persist)
{
    if (!integral_zone_valid(zone_c))
    {
        return ESP_ERR_INVALID_ARG;
    }
    lock();
    s_cfg.integral_zone_c = zone_c;
    unlock();
    if (persist)
    {
        return persist_config_blob();
    }
    return ESP_OK;
}

bool config_store_get_soak_wait(void)
{
    lock();
    bool value = s_cfg.soak_wait;
    unlock();
    return value;
}

esp_err_t config_store_set_soak_wait(bool enabled, bool persist)
{
    lock();
    s_cfg.soak_wait = enabled;
    unlock();
    if (persist)
    {
        return persist_config_blob();
    }
    return ESP_OK;
}

esp_err_t config_store_save_all(void)
{
    esp_err_t err = persist_config_blob();
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "config_store_save_all failed: %s", esp_err_to_name(err));
    }
    return err;
}
