// nvm_param.c
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "nvm_param.h"
#include "sdkconfig.h"
#include "esp_err.h"
#ifndef LOG_LOCAL_LEVEL
    #define LOG_LOCAL_LEVEL ESP_LOG_INFO
#endif
#include "esp_log.h"
#include "nvs_flash.h"
#include "nvs.h"

static const char *TAG = "NVM_PARAM";
static const char *NAMESPACE = "pidreg";
#define NVS_SCHEMA_VERSION 1

/* Helper to reduce NVS open/close boilerplate */
static esp_err_t nvm_open(nvs_open_mode_t mode, nvs_handle_t *h)
{
    return nvs_open(NAMESPACE, mode, h);
}

esp_err_t nvm_param_init(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_LOGW(TAG, "NVS partition needs erase, erasing and retrying");
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "nvs_flash_init failed: %s", esp_err_to_name(err));
        return err;
    }
    // Verify schema version in NVS
    nvs_handle_t h;
    esp_err_t r = nvm_open(NVS_READWRITE, &h);
    if (r == ESP_OK)
    {
        uint32_t stored_ver = 0;
        r = nvs_get_u32(h, "nvs_schema_version", &stored_ver);
        if (r == ESP_ERR_NVS_NOT_FOUND)
        {
            // First-time run: write current schema version
            ESP_LOGI(TAG, "NVS schema version not found, initializing to %d", NVS_SCHEMA_VERSION);
            r = nvs_set_u32(h, "nvs_schema_version", NVS_SCHEMA_VERSION);
            if (r == ESP_OK)
            {
                r = nvs_commit(h);
            }
        }
        else if (r == ESP_OK)
        {
            if (stored_ver != NVS_SCHEMA_VERSION)
            {
                ESP_LOGW(TAG,
                         "NVS schema mismatch: stored=%d current=%d. Erasing params and "
                         "reinitializing.",
                         stored_ver,
                         NVS_SCHEMA_VERSION);
                // Erase known parameter keys to avoid incompatible data
                nvm_erase_params();
                // Update stored schema version
                r = nvs_set_u32(h, "nvs_schema_version", NVS_SCHEMA_VERSION);
                if (r == ESP_OK)
                {
                    r = nvs_commit(h);
                }
            }
        }
        else
        {
            ESP_LOGW(TAG, "Failed to read nvs_schema_version: %s", esp_err_to_name(r));
        }
        nvs_close(h);
    }
    else
    {
        ESP_LOGW(TAG, "Failed to open NVS namespace for schema check: %s", esp_err_to_name(r));
    }
    return ESP_OK;
}

static bool floats_equal(const float *a, const float *b)
{
    return memcmp(a, b, sizeof(float)) == 0;
}

esp_err_t nvm_save_pid(float kp, float ki, float kd)
{
    nvs_handle_t h;
    esp_err_t err = nvm_open(NVS_READWRITE, &h);
    if (err != ESP_OK)
    {
        return err;
    }

    bool needs_write = false;
    float existing;
    size_t sz = sizeof(float);
    if (nvs_get_blob(h, "kp", &existing, &sz) != ESP_OK || !floats_equal(&existing, &kp))
    {
        needs_write = true;
    }
    sz = sizeof(float);
    if (nvs_get_blob(h, "ki", &existing, &sz) != ESP_OK || !floats_equal(&existing, &ki))
    {
        needs_write = true;
    }
    sz = sizeof(float);
    if (nvs_get_blob(h, "kd", &existing, &sz) != ESP_OK || !floats_equal(&existing, &kd))
    {
        needs_write = true;
    }

    if (!needs_write)
    {
        nvs_close(h);
        ESP_LOGI(TAG, "PID gains unchanged, skipping NVS write");
        return ESP_OK;
    }

    // Store floats as blobs (NVS doesn't have native float support)
    err = nvs_set_blob(h, "kp", &kp, sizeof(float));
    if (err == ESP_OK)
    {
        err = nvs_set_blob(h, "ki", &ki, sizeof(float));
    }
    if (err == ESP_OK)
    {
        err = nvs_set_blob(h, "kd", &kd, sizeof(float));
    }
    if (err == ESP_OK)
    {
        err = nvs_commit(h);
    }
    nvs_close(h);
    if (err == ESP_OK)
    {
        ESP_LOGI(TAG, "PID gains saved: kp=%.1f ki=%.1f kd=%.1f", kp, ki, kd);
    }
    else
    {
        ESP_LOGE(TAG, "Failed to save PID gains: %s", esp_err_to_name(err));
    }
    return err;
}

esp_err_t nvm_load_pid(float *kp, float *ki, float *kd)
{
    nvs_handle_t h;
    esp_err_t err = nvm_open(NVS_READONLY, &h);
    if (err != ESP_OK)
    {
        return err;
    }

    size_t required;
    if (kp)
    {
        required = sizeof(float);
        err = nvs_get_blob(h, "kp", kp, &required);
    }
    if (err == ESP_OK && ki)
    {
        required = sizeof(float);
        err = nvs_get_blob(h, "ki", ki, &required);
    }
    if (err == ESP_OK && kd)
    {
        required = sizeof(float);
        err = nvs_get_blob(h, "kd", kd, &required);
    }
    nvs_close(h);
    if (err == ESP_OK)
    {
        ESP_LOGI(TAG,
                 "PID gains loaded: kp=%.1f ki=%.1f kd=%.1f",
                 kp ? *kp : 0.0f,
                 ki ? *ki : 0.0f,
                 kd ? *kd : 0.0f);
    }
    else
    {
        ESP_LOGW(TAG, "PID gains not found or failed to load: %s", esp_err_to_name(err));
    }
    return err;
}

esp_err_t nvm_save_points(const regulation_point_t points[])
{
    nvs_handle_t h;
    esp_err_t err = nvm_open(NVS_READWRITE, &h);
    if (err != ESP_OK)
    {
        return err;
    }
    regulation_point_t existing[MAX_POINTS];
    size_t required = sizeof(existing);
    bool needs_write = false;
    esp_err_t read = nvs_get_blob(h, "points", existing, &required);
    if (read != ESP_OK || required != sizeof(existing) ||
        memcmp(existing, points, sizeof(existing)) != 0)
    {
        needs_write = true;
    }

    if (!needs_write)
    {
        nvs_close(h);
        ESP_LOGI(TAG, "Regulation points unchanged, skipping NVS write");
        return ESP_OK;
    }
    // store as blob
    err = nvs_set_blob(h, "points", (const void *)points, sizeof(regulation_point_t) * MAX_POINTS);
    if (err == ESP_OK)
    {
        err = nvs_commit(h);
    }
    nvs_close(h);
    if (err == ESP_OK)
    {
        ESP_LOGI(TAG, "Saved %d regulation points", MAX_POINTS);
    }
    else
    {
        ESP_LOGE(TAG, "Failed to save points: %s", esp_err_to_name(err));
    }
    return err;
}

esp_err_t nvm_load_points(regulation_point_t points[])
{
    nvs_handle_t h;
    esp_err_t err = nvm_open(NVS_READONLY, &h);
    if (err != ESP_OK)
    {
        return err;
    }
    size_t required = sizeof(regulation_point_t) * MAX_POINTS;
    err = nvs_get_blob(h, "points", (void *)points, &required);
    nvs_close(h);
    if (err == ESP_OK)
    {
        ESP_LOGI(TAG, "Loaded %d regulation points", MAX_POINTS);
    }
    else
    {
        ESP_LOGW(TAG, "Points not found or failed to load: %s", esp_err_to_name(err));
    }
    return err;
}

esp_err_t nvm_erase_params(void)
{
    nvs_handle_t h;
    esp_err_t err = nvm_open(NVS_READWRITE, &h);
    if (err != ESP_OK)
    {
        return err;
    }
    // Erase the entire namespace so no stale keys (pwm/point/mode/fault/schema
    // version, ...) survive a reset to defaults.
    err = nvs_erase_all(h);
    if (err == ESP_OK)
    {
        err = nvs_commit(h);
    }
    nvs_close(h);
    if (err == ESP_OK)
    {
        ESP_LOGI(TAG, "Erased entire NVS namespace (%s)", NAMESPACE);
    }
    else
    {
        ESP_LOGE(TAG, "Failed to erase NVS namespace: %s", esp_err_to_name(err));
    }
    return err;
}

esp_err_t nvm_save_pwm_params(uint32_t pwm_cycle_sec, uint8_t pwm_step_percent)
{
    nvs_handle_t h;
    esp_err_t err = nvm_open(NVS_READWRITE, &h);
    if (err != ESP_OK)
    {
        return err;
    }
    uint32_t existing_cycle = 0;
    uint8_t existing_step = 0;
    bool needs_write = false;
    if (nvs_get_u32(h, "pwm_cycle", &existing_cycle) != ESP_OK || existing_cycle != pwm_cycle_sec)
    {
        needs_write = true;
    }
    if (nvs_get_u8(h, "pwm_step", &existing_step) != ESP_OK || existing_step != pwm_step_percent)
    {
        needs_write = true;
    }

    if (!needs_write)
    {
        nvs_close(h);
        ESP_LOGI(TAG, "PWM params unchanged, skipping NVS write");
        return ESP_OK;
    }
    err = nvs_set_u32(h, "pwm_cycle", pwm_cycle_sec);
    if (err == ESP_OK)
    {
        err = nvs_set_u8(h, "pwm_step", pwm_step_percent);
    }
    if (err == ESP_OK)
    {
        err = nvs_commit(h);
    }
    nvs_close(h);
    if (err == ESP_OK)
    {
        ESP_LOGI(
            TAG, "PWM params saved: cycle=%d sec, step=%d%%", (int)pwm_cycle_sec, pwm_step_percent);
    }
    else
    {
        ESP_LOGE(TAG, "Failed to save PWM params: %s", esp_err_to_name(err));
    }
    return err;
}

esp_err_t nvm_load_pwm_params(uint32_t *pwm_cycle_sec, uint8_t *pwm_step_percent)
{
    nvs_handle_t h;
    esp_err_t err = nvm_open(NVS_READONLY, &h);
    if (err != ESP_OK)
    {
        return err;
    }
    if (pwm_cycle_sec)
    {
        err = nvs_get_u32(h, "pwm_cycle", pwm_cycle_sec);
    }
    if (err == ESP_OK && pwm_step_percent)
    {
        err = nvs_get_u8(h, "pwm_step", pwm_step_percent);
    }
    nvs_close(h);
    if (err == ESP_OK)
    {
        ESP_LOGI(TAG,
                 "PWM params loaded: cycle=%d sec, step=%d%%",
                 pwm_cycle_sec ? *pwm_cycle_sec : 0,
                 pwm_step_percent ? *pwm_step_percent : 0);
    }
    else
    {
        ESP_LOGW(TAG, "PWM params not found or failed to load: %s", esp_err_to_name(err));
    }
    return err;
}

esp_err_t nvm_save_point_params(int temp_setpoint, int time_minutes)
{
    if (temp_setpoint < -50)
    {
        temp_setpoint = -50;
    }
    else if (temp_setpoint > 1000)
    {
        temp_setpoint = 1000;
    }

    if (time_minutes < 0)
    {
        time_minutes = 0;
    }
    else if (time_minutes > 9999)
    {
        time_minutes = 9999;
    }

    nvs_handle_t h;
    esp_err_t err = nvm_open(NVS_READWRITE, &h);
    if (err != ESP_OK)
    {
        return err;
    }
    int32_t existing_temp = 0;
    int32_t existing_time = 0;
    bool needs_write = false;
    if (nvs_get_i32(h, "point_temp", &existing_temp) != ESP_OK || existing_temp != temp_setpoint)
    {
        needs_write = true;
    }
    if (nvs_get_i32(h, "point_time", &existing_time) != ESP_OK || existing_time != time_minutes)
    {
        needs_write = true;
    }

    if (!needs_write)
    {
        nvs_close(h);
        ESP_LOGI(TAG, "Point params unchanged, skipping NVS write");
        return ESP_OK;
    }
    err = nvs_set_i32(h, "point_temp", temp_setpoint);
    if (err == ESP_OK)
    {
        err = nvs_set_i32(h, "point_time", time_minutes);
    }
    if (err == ESP_OK)
    {
        err = nvs_commit(h);
    }
    nvs_close(h);
    if (err == ESP_OK)
    {
        ESP_LOGI(TAG, "Point params saved: temp=%dC, time=%d min", temp_setpoint, time_minutes);
    }
    else
    {
        ESP_LOGE(TAG, "Failed to save Point params: %s", esp_err_to_name(err));
    }
    return err;
}

esp_err_t nvm_load_point_params(int *temp_setpoint, int *time_minutes)
{
    nvs_handle_t h;
    esp_err_t err = nvm_open(NVS_READONLY, &h);
    if (err != ESP_OK)
    {
        return err;
    }
    int32_t temp32, time32;
    if (temp_setpoint)
    {
        err = nvs_get_i32(h, "point_temp", &temp32);
        if (err == ESP_OK)
        {
            int temp = (int)temp32;
            if (temp < -50)
            {
                temp = -50;
            }
            else if (temp > 1000)
            {
                temp = 1000;
            }
            *temp_setpoint = temp;
        }
    }
    if (err == ESP_OK && time_minutes)
    {
        err = nvs_get_i32(h, "point_time", &time32);
        if (err == ESP_OK)
        {
            int time = (int)time32;
            if (time < 0)
            {
                time = 0;
            }
            else if (time > 9999)
            {
                time = 9999;
            }
            *time_minutes = time;
        }
    }
    nvs_close(h);
    if (err == ESP_OK)
    {
        ESP_LOGI(TAG,
                 "Point params loaded: temp=%dC, time=%d min",
                 temp_setpoint ? *temp_setpoint : 0,
                 time_minutes ? *time_minutes : 0);
    }
    else
    {
        ESP_LOGW(TAG, "Point params not found or failed to load: %s", esp_err_to_name(err));
    }
    return err;
}

esp_err_t nvm_save_regulation_mode(uint8_t mode)
{
    nvs_handle_t h;
    esp_err_t err = nvm_open(NVS_READWRITE, &h);
    if (err != ESP_OK)
    {
        return err;
    }
    uint8_t existing = 0xFF;
    if (nvs_get_u8(h, "reg_mode", &existing) == ESP_OK && existing == mode)
    {
        nvs_close(h);
        ESP_LOGI(
            TAG, "Regulation mode already %s, skipping NVS write", mode == 0 ? "Point" : "Curve");
        return ESP_OK;
    }
    err = nvs_set_u8(h, "reg_mode", mode);
    if (err == ESP_OK)
    {
        err = nvs_commit(h);
    }
    nvs_close(h);
    if (err == ESP_OK)
    {
        ESP_LOGI(TAG, "Regulation mode saved: %s", mode == 0 ? "Point" : "Curve");
    }
    else
    {
        ESP_LOGE(TAG, "Failed to save regulation mode: %s", esp_err_to_name(err));
    }
    return err;
}

esp_err_t nvm_load_regulation_mode(uint8_t *mode)
{
    nvs_handle_t h;
    esp_err_t err = nvm_open(NVS_READONLY, &h);
    if (err != ESP_OK)
    {
        return err;
    }
    if (mode)
    {
        err = nvs_get_u8(h, "reg_mode", mode);
    }
    nvs_close(h);
    if (err == ESP_OK)
    {
        ESP_LOGI(
            TAG, "Regulation mode loaded: %s", mode ? (*mode == 0 ? "Point" : "Curve") : "NULL");
    }
    else
    {
        ESP_LOGW(TAG, "Regulation mode not found or failed to load: %s", esp_err_to_name(err));
    }
    return err;
}

esp_err_t nvm_save_config_blob(const nvm_config_blob_t *blob)
{
    if (blob == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }
    nvs_handle_t h;
    esp_err_t err = nvm_open(NVS_READWRITE, &h);
    if (err != ESP_OK)
    {
        return err;
    }
    /* Stamp magic/version on a copy so callers cannot store garbage. */
    nvm_config_blob_t stamped = *blob;
    stamped.magic = NVM_CONFIG_BLOB_MAGIC;
    stamped.version = NVM_CONFIG_BLOB_VERSION;
    stamped.reserved = 0;
    memset(stamped.reserved2, 0, sizeof(stamped.reserved2));
    err = nvs_set_blob(h, "cfg_blob", &stamped, sizeof(stamped));
    if (err == ESP_OK)
    {
        err = nvs_commit(h);
    }
    nvs_close(h);
    if (err == ESP_OK)
    {
        ESP_LOGI(TAG, "Config blob saved (%u bytes)", (unsigned)sizeof(stamped));
    }
    else
    {
        ESP_LOGW(TAG, "Config blob save failed: %s", esp_err_to_name(err));
    }
    return err;
}

esp_err_t nvm_load_config_blob(nvm_config_blob_t *blob)
{
    if (blob == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }
    nvs_handle_t h;
    esp_err_t err = nvm_open(NVS_READONLY, &h);
    if (err != ESP_OK)
    {
        return err;
    }
    size_t required = sizeof(*blob);
    err = nvs_get_blob(h, "cfg_blob", blob, &required);
    nvs_close(h);
    if (err != ESP_OK)
    {
        return err;
    }
    if (required != sizeof(*blob) || blob->magic != NVM_CONFIG_BLOB_MAGIC ||
        blob->version != NVM_CONFIG_BLOB_VERSION)
    {
        ESP_LOGW(TAG,
                 "Config blob rejected (size=%u magic=0x%08lx ver=%u)",
                 (unsigned)required,
                 (unsigned long)blob->magic,
                 blob->version);
        return ESP_ERR_INVALID_VERSION;
    }
    return ESP_OK;
}

esp_err_t nvm_save_system_fault(const char *code, int32_t error_code)
{
    // Stored string is truncated to 31 chars (+ NUL) to bound the NVS value size.
    char truncated[32];
    snprintf(truncated, sizeof(truncated), "%s", code != NULL ? code : "");

    nvs_handle_t h;
    esp_err_t err = nvm_open(NVS_READWRITE, &h);
    if (err != ESP_OK)
    {
        return err;
    }
    err = nvs_set_i32(h, "fault_code", error_code);
    if (err == ESP_OK)
    {
        err = nvs_set_str(h, "fault_str", truncated);
    }
    if (err == ESP_OK)
    {
        err = nvs_commit(h);
    }
    nvs_close(h);
    if (err == ESP_OK)
    {
        ESP_LOGI(TAG, "System fault saved: code=%s error_code=%ld", truncated, (long)error_code);
    }
    else
    {
        ESP_LOGE(TAG, "Failed to save system fault: %s", esp_err_to_name(err));
    }
    return err;
}

esp_err_t nvm_load_system_fault(char *code_buf, size_t buf_len, int32_t *error_code)
{
    if (error_code != NULL)
    {
        *error_code = 0;
    }
    if (code_buf != NULL && buf_len > 0)
    {
        code_buf[0] = '\0';
    }

    nvs_handle_t h;
    esp_err_t err = nvm_open(NVS_READONLY, &h);
    if (err != ESP_OK)
    {
        return err;
    }

    size_t required = 0;
    err = nvs_get_str(h, "fault_str", NULL, &required);
    if (err != ESP_OK)
    {
        // Includes ESP_ERR_NVS_NOT_FOUND when no fault is stored; outputs stay cleared.
        nvs_close(h);
        return err;
    }

    if (code_buf != NULL && buf_len > 0)
    {
        if (buf_len >= required)
        {
            size_t len = buf_len;
            err = nvs_get_str(h, "fault_str", code_buf, &len);
        }
        else
        {
            // Stored string is longer than the caller's buffer (cannot happen for
            // values written by nvm_save_system_fault(), which truncates to 31
            // chars): read via a temporary buffer and truncate bounds-safely.
            char *stored = (char *)malloc(required);
            if (stored == NULL)
            {
                err = ESP_ERR_NO_MEM;
            }
            else
            {
                size_t len = required;
                err = nvs_get_str(h, "fault_str", stored, &len);
                if (err == ESP_OK)
                {
                    snprintf(code_buf, buf_len, "%s", stored);
                }
                free(stored);
            }
        }
    }

    if (err == ESP_OK)
    {
        int32_t stored_code = 0;
        if (nvs_get_i32(h, "fault_code", &stored_code) == ESP_OK && error_code != NULL)
        {
            *error_code = stored_code;
        }
        ESP_LOGI(TAG,
                 "System fault loaded: code=%s error_code=%ld",
                 code_buf != NULL ? code_buf : "",
                 (long)stored_code);
    }
    nvs_close(h);
    if (err != ESP_OK)
    {
        ESP_LOGW(TAG, "Failed to load system fault: %s", esp_err_to_name(err));
    }
    return err;
}

void nvm_clear_system_fault(void)
{
    nvs_handle_t h;
    if (nvm_open(NVS_READWRITE, &h) != ESP_OK)
    {
        return;
    }
    // Best-effort: ignore errors (e.g. ESP_ERR_NVS_NOT_FOUND when already clear).
    (void)nvs_erase_key(h, "fault_code");
    (void)nvs_erase_key(h, "fault_str");
    (void)nvs_commit(h);
    nvs_close(h);
}
