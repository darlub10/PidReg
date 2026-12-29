// api_handlers.c - JSON/API HTTP handlers for the embedded web server.
#include <string.h>
#include <stdio.h>
#include <inttypes.h>
#include <stdbool.h>
#include <math.h>
#include "esp_log.h"
#include "esp_http_server.h"
#include "esp_system.h"
#include "cJSON.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "temp_reg.h"
#include "config_store.h"
#include "temp_measurement.h"
#include "app_menu.h"
#include "wifi.h"
#include "api_handlers.h"

// Tag for logs
static const char *TAG = "ESP32C6-AP-HTTP";

// Constants for validation and buffer sizes.
// Temperature limits are defined once in config_store.h (CFG_TEMP_*).
#define TEMP_MIN_C CFG_TEMP_MIN_C
#define TEMP_MAX_C CFG_TEMP_MAX_C
// PID gain validation limits (float values, range 0.0-1000.0)
#define PID_GAIN_MIN           0.0f
#define PID_GAIN_MAX           1000.0f
#define HTTP_POST_BUFFER_SIZE  2048
#define HTTP_SMALL_BUFFER_SIZE 1024

/**
 * @brief Read a complete request body into a NUL-terminated buffer.
 * Sends 413 (too large) / 408 (timeout) on failure. Used by every POST
 * handler - previously this loop was copy-pasted with different sizes
 * (and /save assumed a single recv returned everything).
 */
static bool read_request_body(httpd_req_t *req, char *buf, size_t buf_size)
{
    if (buf == NULL || buf_size == 0)
    {
        return false;
    }
    buf[0] = '\0';
    if ((size_t)req->content_len >= buf_size)
    {
        httpd_resp_send_err(req, HTTPD_413_CONTENT_TOO_LARGE, "Body too large");
        return false;
    }
    int32_t remaining = (int32_t)req->content_len;
    int32_t received = 0;
    while (remaining > 0)
    {
        int ret = httpd_req_recv(req, buf + received, (size_t)remaining);
        if (ret <= 0)
        {
            if (ret == HTTPD_SOCK_ERR_TIMEOUT)
            {
                httpd_resp_send_408(req);
            }
            return false;
        }
        received += ret;
        remaining -= ret;
    }
    buf[received] = '\0';
    return true;
}

static void generate_status_json(char *json, size_t json_size)
{
    /* All regulation fields come from ONE snapshot taken under the
     * temp_reg mutex, so the JSON can never tear across a start/stop/
     * fault transition. measured_c is NAN when no valid sample exists
     * and must not be emitted as a JSON number (handled below). */
    regulation_status_snapshot_t rsnap;
    bool have_reg = regulation_get_status_snapshot(&rsnap);
    if (!have_reg)
    {
        memset(&rsnap, 0, sizeof(rsnap));
        rsnap.measured_c = NAN;
        rsnap.target_c = NAN;
    }
    uint32_t elapsed = rsnap.elapsed_sec;
    uint32_t remaining = rsnap.remaining_sec;
    uint32_t total = rsnap.total_sec;
    float target_temp = rsnap.target_c;
    uint32_t sess_id = rsnap.session_id;
    bool reg = rsnap.regulating;
    float measured_temp = rsnap.measured_c;
    bool sensor_error = rsnap.sensor_error;
    const char *system_error = rsnap.system_error_str[0] != '\0' ? rsnap.system_error_str : NULL;

    char measured_buf[24];
    char target_buf[24];
    if (isnan(measured_temp))
    {
        strcpy(measured_buf, "null");
    }
    else
    {
        snprintf(measured_buf, sizeof(measured_buf), "%.1f", (double)measured_temp);
    }
    if (isnan(target_temp))
    {
        strcpy(target_buf, "null");
    }
    else
    {
        snprintf(target_buf, sizeof(target_buf), "%.1f", (double)target_temp);
    }

    char system_error_buf[48];
    if (system_error != NULL)
    {
        snprintf(system_error_buf, sizeof(system_error_buf), "\"%s\"", system_error);
    }
    else
    {
        strcpy(system_error_buf, "null");
    }

    /* Mode/point/curve preview from config_store RAM - /status is polled
     * at 1 Hz by every browser; it must not open NVS three times per call. */
    uint8_t mode = config_store_get_mode();
    int point_temp = config_store_get_point_temp();
    int point_time = config_store_get_point_time();

    uint32_t curve_total_min = 0;
    int curve_start_temp = 0;
    bool curve_has_point = false;
    regulation_point_t curve_points[MAX_POINTS];
    config_store_get_points(curve_points);
    for (int i = 0; i < MAX_POINTS; i++)
    {
        if (curve_points[i].enabled)
        {
            if (!curve_has_point)
            {
                curve_start_temp = curve_points[i].start_temp_c;
                curve_has_point = true;
            }
            curve_total_min += curve_points[i].time_min;
        }
    }

    /* Legacy fields (measured, target, point_*, curve_*) are kept for the
     * existing web UI alongside the API_SCHEMA status fields. */
    snprintf(json,
             json_size,
             "{\"measured\":%s,\"target\":%s,\"elapsed\":%lu,\"remaining\":%lu,\"total\":%lu,"
             "\"pwm_duty\":%u,\"regulating\":%d,\"session_id\":%lu,\"mode\":%d,\"point_temp\":%d,"
             "\"point_time\":%d,\"curve_temp\":%d,\"curve_time\":%lu,\"sensor_error\":%s,"
             "\"system_error\":%s,\"error_code\":%d}",
             measured_buf,
             target_buf,
             (unsigned long)elapsed,
             (unsigned long)remaining,
             (unsigned long)total,
             rsnap.pwm_duty,
             reg ? 1 : 0,
             (unsigned long)sess_id,
             mode,
             point_temp,
             point_time,
             curve_start_temp,
             (unsigned long)curve_total_min,
             sensor_error ? "true" : "false",
             system_error_buf,
             rsnap.error_code);
}

// Handler for POST /on - start regulation in the configured mode.
// Profile construction + sensor validation live in regulation_start_mode()
// (shared with the OLED menu); this handler only maps HTTP <-> that call.
esp_err_t on_post_handler(httpd_req_t *req)
{
    ESP_LOGI(TAG, "Regulation ON handler (POST)");

    uint8_t mode = config_store_get_mode();
    esp_err_t err = regulation_start_mode(mode);
    if (err != ESP_OK)
    {
        ESP_LOGW(TAG, "Start refused: %s", esp_err_to_name(err));
        char buf[128];
        snprintf(buf, sizeof(buf), "{\"ok\":false,\"error\":\"%s\"}", esp_err_to_name(err));
        httpd_resp_set_type(req, "application/json");
        httpd_resp_send(req, buf, strlen(buf));
        return err;
    }

    httpd_resp_set_status(req, "302 Found");
    httpd_resp_set_hdr(req, "Location", "/");
    httpd_resp_send(req, NULL, 0);
    return ESP_OK;
}

// Handler for POST /off
esp_err_t off_post_handler(httpd_req_t *req)
{
    ESP_LOGI(TAG, "Regulation OFF handler (POST)");
    stop_regulation();

    // Redirect back to home
    httpd_resp_set_status(req, "302 Found");
    httpd_resp_set_hdr(req, "Location", "/");
    httpd_resp_send(req, NULL, 0);

    return ESP_OK;
}

// Handler for /set - processing received data (POST as JSON)
esp_err_t set_post_handler(httpd_req_t *req)
{
    char buf[HTTP_POST_BUFFER_SIZE] = {0}; // Buffer for POST body (JSON)
    if (!read_request_body(req, buf, sizeof(buf)))
    {
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Received /set POST (%u bytes)", (unsigned)strlen(buf));

    // Parse JSON using cJSON
    cJSON *root = cJSON_Parse(buf);
    if (root == NULL)
    {
        ESP_LOGE(TAG, "Invalid JSON");
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *points_arr = cJSON_GetObjectItem(root, "points");
    if (!cJSON_IsArray(points_arr))
    {
        ESP_LOGE(TAG, "Missing points array");
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing points array");
        return ESP_FAIL;
    }
    size_t arr_size = cJSON_GetArraySize(points_arr);
    if (arr_size > MAX_POINTS)
    {
        ESP_LOGE(TAG, "Points array too large: %d > %d", (int)arr_size, MAX_POINTS);
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Too many points");
        return ESP_FAIL;
    }
    // Shorter arrays are accepted: missing entries keep safe defaults below.

    regulation_point_t temp_points[MAX_POINTS];

    // Initialize all points with defaults first to prevent garbage values
    for (uint8_t i = 0; i < MAX_POINTS; i++)
    {
        temp_points[i].enabled = 0;
        temp_points[i].time_min = 0;
        temp_points[i].start_temp_c = 20; // 20°C
        temp_points[i].end_temp_c = 20;   // 20°C
    }

    for (uint8_t i = 0; i < MAX_POINTS; i++)
    {
        cJSON *p = cJSON_GetArrayItem(points_arr, i);
        if (p == NULL || !cJSON_IsObject(p))
        {
            ESP_LOGW(TAG, "Invalid point object at %d, using defaults", i);
            continue;
        }

        cJSON *enabled_item = cJSON_GetObjectItem(p, "enabled");
        cJSON *time_item = cJSON_GetObjectItem(p, "time_min");
        cJSON *start_item = cJSON_GetObjectItem(p, "start_temp");
        cJSON *end_item = cJSON_GetObjectItem(p, "end_temp");

        // Present-but-wrong-type fields are a client bug: reject loudly
        // instead of silently substituting defaults.
        if ((enabled_item != NULL && !cJSON_IsBool(enabled_item)) ||
            (time_item != NULL && !cJSON_IsNumber(time_item)) ||
            (start_item != NULL && !cJSON_IsNumber(start_item)) ||
            (end_item != NULL && !cJSON_IsNumber(end_item)))
        {
            ESP_LOGE(TAG, "Point %d has a field with the wrong type", i);
            cJSON_Delete(root);
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid point field type");
            return ESP_FAIL;
        }

        if (enabled_item && cJSON_IsBool(enabled_item))
        {
            temp_points[i].enabled = cJSON_IsTrue(enabled_item);
        }
        else
        {
            temp_points[i].enabled = false;
        }

        if (time_item && cJSON_IsNumber(time_item))
        {
            int32_t t = time_item->valueint;
            if (t < 0)
            {
                t = 0;
            }
            temp_points[i].time_min = (uint32_t)t;
        }
        else
        {
            temp_points[i].time_min = 0;
        }

        if (start_item && cJSON_IsNumber(start_item))
        {
            // Clamp to valid range (TEMP_MIN_C to TEMP_MAX_C)
            int32_t temp_val = start_item->valueint;
            if (temp_val < TEMP_MIN_C)
            {
                temp_val = TEMP_MIN_C;
            }
            if (temp_val > TEMP_MAX_C)
            {
                temp_val = TEMP_MAX_C;
            }
            temp_points[i].start_temp_c = (int16_t)temp_val;
        }
        else
        {
            temp_points[i].start_temp_c = 20; // 20°C
        }

        if (end_item && cJSON_IsNumber(end_item))
        {
            // Clamp to valid range (TEMP_MIN_C to TEMP_MAX_C)
            int32_t temp_val = end_item->valueint;
            if (temp_val < TEMP_MIN_C)
            {
                temp_val = TEMP_MIN_C;
            }
            if (temp_val > TEMP_MAX_C)
            {
                temp_val = TEMP_MAX_C;
            }
            temp_points[i].end_temp_c = (int16_t)temp_val;
        }
        else
        {
            temp_points[i].end_temp_c = 20; // 20°C
        }

        ESP_LOGI(TAG,
                 "Point %d: enabled=%d, time=%d min, start_temp=%d°C, end_temp=%d°C",
                 i + 1,
                 temp_points[i].enabled,
                 temp_points[i].time_min,
                 temp_points[i].start_temp_c,
                 temp_points[i].end_temp_c);
    }

    // Store the points
    set_points(temp_points);

    cJSON_Delete(root);

    ESP_LOGI(TAG, "Regulation parameters stored in RAM.");

    // Print all points
    ESP_LOGI(TAG, "All points:");
    for (uint8_t i = 0; i < MAX_POINTS; i++)
    {
        ESP_LOGI(TAG,
                 "Point %d: enabled=%d, time=%" PRIu32 " min, start_temp=%d°C, end_temp=%d°C",
                 i + 1,
                 temp_points[i].enabled,
                 temp_points[i].time_min,
                 temp_points[i].start_temp_c,
                 temp_points[i].end_temp_c);
    }

    // Redirect back to config (client handles reload, but send redirect for safety)
    httpd_resp_set_status(req, "302 Found");
    httpd_resp_set_hdr(req, "Location", "/config");
    httpd_resp_send(req, NULL, 0);

    return ESP_OK;
}

// Configuration of URI handlers

// POST /save -> persist current points and PID gains to NVS
esp_err_t save_post_handler(httpd_req_t *req)
{
    ESP_LOGI(TAG, "save_post_handler called");
    // Read optional body; if present parse JSON for optional pid/pwm/points.
    // (Previously a single recv was assumed to return everything, and an
    // oversized body was silently ignored while RAM values were saved.)
    char buf[HTTP_SMALL_BUFFER_SIZE] = {0};
    if (req->content_len > 0 && !read_request_body(req, buf, sizeof(buf)))
    {
        return ESP_FAIL;
    }

    // If body present, try to parse pid/points/pwm and validate
    if (strlen(buf) > 0)
    {
        cJSON *root = cJSON_Parse(buf);
        if (root)
        {
            // optional pid object
            cJSON *pid_obj = cJSON_GetObjectItem(root, "pid");
            if (pid_obj && cJSON_IsObject(pid_obj))
            {
                cJSON *kp = cJSON_GetObjectItem(pid_obj, "kp");
                cJSON *ki = cJSON_GetObjectItem(pid_obj, "ki");
                cJSON *kd = cJSON_GetObjectItem(pid_obj, "kd");
                if (kp && ki && kd && cJSON_IsNumber(kp) && cJSON_IsNumber(ki) &&
                    cJSON_IsNumber(kd))
                {
                    float fkp = (float)kp->valuedouble;
                    float fki = (float)ki->valuedouble;
                    float fkd = (float)kd->valuedouble;
                    // Basic sanity checks (limits + finite: NaN would slip
                    // past pure range comparisons)
                    if (!isfinite(fkp) || !isfinite(fki) || !isfinite(fkd) || fkp < PID_GAIN_MIN ||
                        fkp > PID_GAIN_MAX || fki < PID_GAIN_MIN || fki > PID_GAIN_MAX ||
                        fkd < PID_GAIN_MIN || fkd > PID_GAIN_MAX)
                    {
                        ESP_LOGW(TAG, "PID values out of range");
                        cJSON_Delete(root);
                        httpd_resp_set_type(req, "application/json");
                        httpd_resp_send(req,
                                        "{\"ok\":false,\"error\":\"PID out of range\"}",
                                        HTTPD_RESP_USE_STRLEN);
                        return ESP_FAIL;
                    }
                    set_pid_gains(fkp, fki, fkd);
                }
            }

            // optional pwm object (1% resolution fixed; only cycle_sec configurable, min 2s for 50Hz SSR)
            cJSON *pwm_obj = cJSON_GetObjectItem(root, "pwm");
            if (pwm_obj && cJSON_IsObject(pwm_obj))
            {
                cJSON *cycle_sec = cJSON_GetObjectItem(pwm_obj, "cycle_sec");
                if (cycle_sec && cJSON_IsNumber(cycle_sec))
                {
                    int raw_cycle = cycle_sec->valueint;
                    uint32_t icycle = (raw_cycle < (int)CFG_PWM_CYCLE_MIN_SEC)
                                          ? CFG_PWM_CYCLE_MIN_SEC
                                          : (uint32_t)raw_cycle;
                    if (icycle > CFG_PWM_CYCLE_MAX_SEC)
                    {
                        icycle = CFG_PWM_CYCLE_MAX_SEC;
                    }
                    set_pwm_cycle(icycle);
                    ESP_LOGI(
                        TAG, "PWM cycle updated: %lu sec (1%% resolution)", (unsigned long)icycle);
                }
            }

            // optional safety/oven parameters
            cJSON *max_temp_item = cJSON_GetObjectItem(root, "max_temp_c");
            if (max_temp_item && cJSON_IsNumber(max_temp_item))
            {
                float mt = (float)max_temp_item->valuedouble;
                if (isfinite(mt) && mt >= CFG_MAX_TEMP_MIN_C && mt <= CFG_MAX_TEMP_MAX_C)
                {
                    set_max_temp_c(mt);
                }
            }
            cJSON *izone_item = cJSON_GetObjectItem(root, "integral_zone_c");
            if (izone_item && cJSON_IsNumber(izone_item))
            {
                float iz = (float)izone_item->valuedouble;
                if (isfinite(iz) && iz >= CFG_INTEGRAL_ZONE_MIN_C && iz <= CFG_INTEGRAL_ZONE_MAX_C)
                {
                    set_integral_zone_c(iz);
                }
            }
            cJSON *soak_item = cJSON_GetObjectItem(root, "soak_wait");
            if (soak_item && cJSON_IsBool(soak_item))
            {
                set_soak_wait(cJSON_IsTrue(soak_item));
            }

            // optional points override: same shape as /set; reuse validation by building the array and calling set_points
            cJSON *points_arr = cJSON_GetObjectItem(root, "points");
            if (points_arr && cJSON_IsArray(points_arr))
            {
                regulation_point_t new_points[MAX_POINTS];
                // fill defaults then copy available entries with validation
                for (uint8_t i = 0; i < MAX_POINTS; i++)
                {
                    new_points[i].enabled = 0;
                    new_points[i].time_min = 0;
                    new_points[i].start_temp_c = 20;
                    new_points[i].end_temp_c = 20; // 20°C default
                }
                uint8_t copy_n = (uint8_t)cJSON_GetArraySize(points_arr);
                if (copy_n > MAX_POINTS)
                {
                    copy_n = MAX_POINTS;
                }
                for (uint8_t i = 0; i < copy_n; i++)
                {
                    cJSON *p = cJSON_GetArrayItem(points_arr, i);
                    if (!p || !cJSON_IsObject(p))
                    {
                        continue;
                    }
                    cJSON *enabled_item = cJSON_GetObjectItem(p, "enabled");
                    cJSON *time_item = cJSON_GetObjectItem(p, "time_min");
                    cJSON *start_item = cJSON_GetObjectItem(p, "start_temp");
                    cJSON *end_item = cJSON_GetObjectItem(p, "end_temp");
                    new_points[i].enabled =
                        (enabled_item && cJSON_IsBool(enabled_item) && cJSON_IsTrue(enabled_item))
                            ? 1
                            : 0;
                    if (time_item && cJSON_IsNumber(time_item))
                    {
                        int32_t t = time_item->valueint;
                        if (t < 0)
                        {
                            t = 0;
                        }
                        new_points[i].time_min = (uint32_t)t;
                    }
                    if (start_item && cJSON_IsNumber(start_item))
                    {
                        int32_t temp_val = start_item->valueint;
                        if (temp_val < TEMP_MIN_C)
                        {
                            temp_val = TEMP_MIN_C;
                        }
                        if (temp_val > TEMP_MAX_C)
                        {
                            temp_val = TEMP_MAX_C;
                        }
                        new_points[i].start_temp_c = (int16_t)temp_val;
                    }
                    if (end_item && cJSON_IsNumber(end_item))
                    {
                        int32_t temp_val = end_item->valueint;
                        if (temp_val < TEMP_MIN_C)
                        {
                            temp_val = TEMP_MIN_C;
                        }
                        if (temp_val > TEMP_MAX_C)
                        {
                            temp_val = TEMP_MAX_C;
                        }
                        new_points[i].end_temp_c = (int16_t)temp_val;
                    }
                }
                set_points(new_points);
            }
            cJSON_Delete(root);
        }
    }

    // Persist everything through config_store (single NVS writer). RAM is
    // already up to date: set_pid_gains/set_pwm_params/set_points above
    // mirror into config_store, and /point + /mode persist on their own.
    esp_err_t err = config_store_save_all();
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "config_store_save_all failed: %d", err);
        httpd_resp_set_type(req, "application/json");
        httpd_resp_send(req, "{\"ok\":false,\"error\":\"save failed\"}", HTTPD_RESP_USE_STRLEN);
        return err;
    }
    float kp, ki, kd;
    get_pid_gains(&kp, &ki, &kd);
    uint32_t pwm_cycle = get_pwm_cycle();
    float max_temp_c = get_max_temp_c();
    float izone_c = get_integral_zone_c();
    bool soak_wait = get_soak_wait();

    menu_reload_from_nvm();

    char resp_buf[320];
    snprintf(resp_buf,
             sizeof(resp_buf),
             "{\"ok\":true,\"kp\":%.4f,\"ki\":%.6f,\"kd\":%.4f,\"pwm_cycle\":%lu,"
             "\"max_temp_c\":%.1f,\"integral_zone_c\":%.1f,\"soak_wait\":%s}",
             (double)kp,
             (double)ki,
             (double)kd,
             (unsigned long)pwm_cycle,
             (double)max_temp_c,
             (double)izone_c,
             soak_wait ? "true" : "false");
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, resp_buf, strlen(resp_buf));
    return ESP_OK;
}

// Handler for /point GET - Returns Point regulation parameters
esp_err_t point_get_handler(httpd_req_t *req)
{
    int temp = config_store_get_point_temp();
    int time = config_store_get_point_time();
    esp_err_t err = ESP_OK; // config_store always has values (defaults loaded)

    char json[128];
    if (err == ESP_OK)
    {
        snprintf(json, sizeof(json), "{\"ok\":true,\"temp\":%d,\"time\":%d}", temp, time);
    }
    else
    {
        snprintf(json,
                 sizeof(json),
                 "{\"ok\":false,\"error\":\"not_found\",\"temp\":%d,\"time\":%d}",
                 temp,
                 time);
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json, strlen(json));
    return ESP_OK;
}

// Handler for /point POST - Saves Point regulation parameters
esp_err_t point_post_handler(httpd_req_t *req)
{
    char buf[256] = {0};
    if (!read_request_body(req, buf, sizeof(buf)))
    {
        return ESP_FAIL;
    }

    cJSON *root = cJSON_Parse(buf);
    if (!root)
    {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *temp_item = cJSON_GetObjectItem(root, "temp");
    cJSON *time_item = cJSON_GetObjectItem(root, "time");

    if (!temp_item || !time_item || !cJSON_IsNumber(temp_item) || !cJSON_IsNumber(time_item))
    {
        cJSON_Delete(root);
        httpd_resp_set_type(req, "application/json");
        httpd_resp_send(req, "{\"ok\":false,\"error\":\"missing_fields\"}", HTTPD_RESP_USE_STRLEN);
        return ESP_FAIL;
    }

    int temp = temp_item->valueint;
    int time = time_item->valueint;

    // Validate ranges
    if (temp < TEMP_MIN_C || temp > TEMP_MAX_C || time < 0 || time > CFG_POINT_TIME_MAX_MIN)
    {
        cJSON_Delete(root);
        httpd_resp_set_type(req, "application/json");
        httpd_resp_send(req, "{\"ok\":false,\"error\":\"out_of_range\"}", HTTPD_RESP_USE_STRLEN);
        return ESP_FAIL;
    }

    esp_err_t err = config_store_set_point_params(temp, time, true);
    cJSON_Delete(root);

    char resp[128];
    if (err == ESP_OK)
    {
        snprintf(resp, sizeof(resp), "{\"ok\":true,\"temp\":%d,\"time\":%d}", temp, time);
        menu_reload_from_nvm();
    }
    else
    {
        snprintf(resp, sizeof(resp), "{\"ok\":false,\"error\":\"save_failed\"}");
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, resp, strlen(resp));
    return (err == ESP_OK) ? ESP_OK : ESP_FAIL;
}

// Handler for /mode GET - Returns regulation mode preference
esp_err_t mode_get_handler(httpd_req_t *req)
{
    uint8_t mode = config_store_get_mode();
    esp_err_t err = ESP_OK; // config_store always has a mode (default loaded)

    char json[64];
    if (err == ESP_OK)
    {
        snprintf(json, sizeof(json), "{\"ok\":true,\"mode\":%d}", mode);
    }
    else
    {
        snprintf(json, sizeof(json), "{\"ok\":false,\"mode\":%d}", mode);
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json, strlen(json));
    return ESP_OK;
}

// Handler for /mode POST - Saves regulation mode preference
esp_err_t mode_post_handler(httpd_req_t *req)
{

    char buf[128] = {0};
    if (!read_request_body(req, buf, sizeof(buf)))
    {
        return ESP_FAIL;
    }

    cJSON *root = cJSON_Parse(buf);
    if (!root)
    {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *mode_item = cJSON_GetObjectItem(root, "mode");
    if (!mode_item || !cJSON_IsNumber(mode_item))
    {
        cJSON_Delete(root);
        httpd_resp_set_type(req, "application/json");
        httpd_resp_send(req, "{\"ok\":false,\"error\":\"missing_mode\"}", HTTPD_RESP_USE_STRLEN);
        return ESP_FAIL;
    }

    uint8_t mode = (uint8_t)mode_item->valueint;
    if (mode > 1)
    {
        mode = 1; // clamp to valid range
    }

    esp_err_t err = config_store_set_mode(mode, true);
    cJSON_Delete(root);

    char resp[64];
    if (err == ESP_OK)
    {
        snprintf(resp, sizeof(resp), "{\"ok\":true,\"mode\":%d}", mode);
        menu_reload_from_nvm();
    }
    else
    {
        snprintf(resp, sizeof(resp), "{\"ok\":false,\"error\":\"save_failed\"}");
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, resp, strlen(resp));
    return (err == ESP_OK) ? ESP_OK : ESP_FAIL;
}

// Handler for /status - JSON status for AJAX updates
esp_err_t status_json_handler(httpd_req_t *req)
{
    char json[512];
    generate_status_json(json, sizeof(json));

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache, no-store, must-revalidate");
    httpd_resp_set_hdr(req, "Pragma", "no-cache");
    httpd_resp_set_hdr(req, "Expires", "0");
    httpd_resp_send(req, json, strlen(json));
    return ESP_OK;
}

// Profile JSON handler - returns temperature profile points
esp_err_t profile_json_handler(httpd_req_t *req)
{
    regulation_point_t points[MAX_POINTS];
    get_points(points);

    // Build JSON array of profile points
    // Format: [{time:0, temp:20}, {time:10, temp:50}, ...]
    // Temperatures are stored as int16_t (whole degrees)
    char json[1024];
    int len = 0;
    len += snprintf(json + len, sizeof(json) - len, "{\"profile\":[");

    uint32_t cumulative_time = 0;
    bool first = true;
    for (int i = 0; i < MAX_POINTS; i++)
    {
        if (points[i].enabled)
        {
            // Add start point
            if (!first)
            {
                len += snprintf(json + len, sizeof(json) - len, ",");
            }
            len += snprintf(json + len,
                            sizeof(json) - len,
                            "{\"time\":%lu,\"temp\":%d}",
                            cumulative_time,
                            points[i].start_temp_c);
            first = false;

            // Add end point
            cumulative_time += points[i].time_min;
            len += snprintf(json + len,
                            sizeof(json) - len,
                            ",{\"time\":%lu,\"temp\":%d}",
                            cumulative_time,
                            points[i].end_temp_c);
        }
    }

    len += snprintf(json + len, sizeof(json) - len, "]}");

    /* snprintf returns the would-be length: if anything truncated, len now
     * exceeds the buffer - never send that many bytes. */
    if (len < 0 || (size_t)len >= sizeof(json))
    {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Profile too large");
        return ESP_FAIL;
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache, no-store, must-revalidate");
    httpd_resp_set_hdr(req, "Pragma", "no-cache");
    httpd_resp_set_hdr(req, "Expires", "0");
    httpd_resp_send(req, json, len);
    return ESP_OK;
}

esp_err_t pid_get_handler(httpd_req_t *req)
{
    float kp, ki, kd;
    get_pid_gains(&kp, &ki, &kd);
    uint32_t pwm_cycle = get_pwm_cycle();
    float max_temp_c = get_max_temp_c();
    float izone_c = get_integral_zone_c();
    bool soak_wait = get_soak_wait();

    char resp_buf[288];
    snprintf(resp_buf,
             sizeof(resp_buf),
             "{\"ok\":true,\"kp\":%.4f,\"ki\":%.6f,\"kd\":%.4f,\"pwm_cycle\":%lu,"
             "\"max_temp_c\":%.1f,\"integral_zone_c\":%.1f,\"soak_wait\":%s}",
             (double)kp,
             (double)ki,
             (double)kd,
             (unsigned long)pwm_cycle,
             (double)max_temp_c,
             (double)izone_c,
             soak_wait ? "true" : "false");
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_send(req, resp_buf, HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

esp_err_t step_test_post_handler(httpd_req_t *req)
{
    char body[256];
    if (!read_request_body(req, body, sizeof(body)))
    {
        return ESP_FAIL;
    }

    cJSON *root = cJSON_Parse(body);
    if (!cJSON_IsObject(root))
    {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *duty_json = cJSON_GetObjectItemCaseSensitive(root, "duty");
    cJSON *max_temp_json = cJSON_GetObjectItemCaseSensitive(root, "max_temp_c");
    cJSON *max_sec_json = cJSON_GetObjectItemCaseSensitive(root, "max_duration_sec");
    if (!cJSON_IsNumber(duty_json) || !cJSON_IsNumber(max_temp_json) ||
        !cJSON_IsNumber(max_sec_json))
    {
        cJSON_Delete(root);
        httpd_resp_send_err(
            req, HTTPD_400_BAD_REQUEST, "Expected numeric duty, max_temp_c, and max_duration_sec");
        return ESP_FAIL;
    }

    double duty_d = duty_json->valuedouble;
    double max_temp_d = max_temp_json->valuedouble;
    double max_sec_d = max_sec_json->valuedouble;
    cJSON_Delete(root);

    if (!isfinite(duty_d) || duty_d < 0.0 || duty_d > 100.0 || !isfinite(max_temp_d) ||
        !isfinite(max_sec_d) || max_sec_d < 1.0 || max_sec_d > 3600.0)
    {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Step test parameters out of range");
        return ESP_FAIL;
    }

    esp_err_t err = regulation_start_step_test(
        (uint8_t)round(duty_d), (float)max_temp_d, (uint32_t)round(max_sec_d));
    httpd_resp_set_type(req, "application/json");
    if (err != ESP_OK)
    {
        if (err == ESP_ERR_INVALID_STATE)
        {
            httpd_resp_set_status(req, "409 Conflict");
            httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"Busy or invalid sensor\"}");
        }
        else
        {
            httpd_resp_set_status(req, "400 Bad Request");
            httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"Invalid step test parameters\"}");
        }
        return ESP_OK;
    }

    char resp[160];
    snprintf(resp,
             sizeof(resp),
             "{\"ok\":true,\"duty\":%u,\"max_temp_c\":%.1f,\"max_duration_sec\":%lu}",
             (unsigned)round(duty_d),
             max_temp_d,
             (unsigned long)round(max_sec_d));
    httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

static const char *autotune_state_str(pid_autotune_state_t st)
{
    switch (st)
    {
        case AUTOTUNE_RUNNING:
            return "running";
        case AUTOTUNE_DONE:
            return "done";
        case AUTOTUNE_ABORTED:
            return "aborted";
        default:
            return "idle";
    }
}

esp_err_t autotune_get_handler(httpd_req_t *req)
{
    pid_autotune_result_t res;
    regulation_get_autotune_result(&res);
    char resp[288];
    snprintf(resp,
             sizeof(resp),
             "{\"ok\":true,\"state\":\"%s\",\"cycles_done\":%u,\"target_cycles\":%u,"
             "\"ku\":%.4f,\"pu_sec\":%.2f,\"kp\":%.4f,\"ki\":%.6f,\"kd\":%.4f,\"error\":\"%s\"}",
             autotune_state_str(res.state),
             (unsigned)res.cycles_done,
             (unsigned)res.target_cycles,
             (double)res.ku,
             (double)res.pu_sec,
             (double)res.kp,
             (double)res.ki,
             (double)res.kd,
             res.error);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

esp_err_t autotune_post_handler(httpd_req_t *req)
{
    char body[320];
    if (!read_request_body(req, body, sizeof(body)))
    {
        return ESP_FAIL;
    }

    cJSON *root = cJSON_Parse(body);
    if (!cJSON_IsObject(root))
    {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *target_j = cJSON_GetObjectItemCaseSensitive(root, "target_c");
    cJSON *hyst_j = cJSON_GetObjectItemCaseSensitive(root, "hysteresis_c");
    cJSON *out_j = cJSON_GetObjectItemCaseSensitive(root, "output_pct");
    cJSON *max_t_j = cJSON_GetObjectItemCaseSensitive(root, "max_temp_c");
    cJSON *max_s_j = cJSON_GetObjectItemCaseSensitive(root, "max_duration_sec");
    cJSON *cyc_j = cJSON_GetObjectItemCaseSensitive(root, "target_cycles");
    cJSON *rule_j = cJSON_GetObjectItemCaseSensitive(root, "rule");
    cJSON *save_j = cJSON_GetObjectItemCaseSensitive(root, "auto_save");

    pid_autotune_config_t cfg;
    cfg.target_c = cJSON_IsNumber(target_j) ? (float)target_j->valuedouble : 60.0f;
    cfg.hysteresis_c = cJSON_IsNumber(hyst_j) ? (float)hyst_j->valuedouble : 1.0f;
    cfg.output_pct = cJSON_IsNumber(out_j) ? (uint8_t)round(out_j->valuedouble) : 50u;
    cfg.max_temp_c = cJSON_IsNumber(max_t_j) ? (float)max_t_j->valuedouble : get_max_temp_c();
    cfg.max_duration_sec = cJSON_IsNumber(max_s_j) ? (uint32_t)round(max_s_j->valuedouble) : 1800u;
    cfg.target_cycles = cJSON_IsNumber(cyc_j) ? (uint8_t)round(cyc_j->valuedouble) : 4u;
    cfg.rule = AUTOTUNE_RULE_TYREUS_LUYBEN;
    if (cJSON_IsString(rule_j) && strcmp(rule_j->valuestring, "no-overshoot") == 0)
    {
        cfg.rule = AUTOTUNE_RULE_NO_OVERSHOOT;
    }
    bool auto_save = (cJSON_IsBool(save_j) && cJSON_IsTrue(save_j));
    cJSON_Delete(root);

    esp_err_t err = regulation_start_autotune(&cfg, auto_save);
    httpd_resp_set_type(req, "application/json");
    if (err != ESP_OK)
    {
        if (err == ESP_ERR_INVALID_STATE)
        {
            httpd_resp_set_status(req, "409 Conflict");
            httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"Busy or invalid sensor\"}");
        }
        else
        {
            httpd_resp_set_status(req, "400 Bad Request");
            httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"Invalid autotune parameters\"}");
        }
        return ESP_OK;
    }

    httpd_resp_sendstr(req, "{\"ok\":true,\"state\":\"running\"}");
    return ESP_OK;
}

esp_err_t wifi_save_post_handler(httpd_req_t *req)
{
    if (is_regulation_active())
    {
        httpd_resp_set_status(req, "409 Conflict");
        httpd_resp_send(
            req, "Stop regulation before changing Wi-Fi settings", HTTPD_RESP_USE_STRLEN);
        return ESP_OK;
    }

    char body[512];
    if (!read_request_body(req, body, sizeof(body)))
    {
        return ESP_FAIL;
    }

    cJSON *root = cJSON_Parse(body);
    if (!cJSON_IsObject(root))
    {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }
    cJSON *mode_json = cJSON_GetObjectItemCaseSensitive(root, "mode");
    cJSON *ssid_json = cJSON_GetObjectItemCaseSensitive(root, "ssid");
    cJSON *password_json = cJSON_GetObjectItemCaseSensitive(root, "password");
    cJSON *ap_password_json = cJSON_GetObjectItemCaseSensitive(root, "ap_password");
    cJSON *clear_password_json = cJSON_GetObjectItemCaseSensitive(root, "clear_password");
    if (!cJSON_IsString(mode_json) || (ssid_json != NULL && !cJSON_IsString(ssid_json)) ||
        (password_json != NULL && !cJSON_IsString(password_json)) ||
        (ap_password_json != NULL && !cJSON_IsString(ap_password_json)) ||
        (clear_password_json != NULL && !cJSON_IsBool(clear_password_json)))
    {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid Wi-Fi field types");
        return ESP_FAIL;
    }

    wifi_settings_t settings;
    esp_err_t err = wifi_settings_load(&settings);
    if (err != ESP_OK)
    {
        cJSON_Delete(root);
        ESP_LOGE(TAG, "Failed to load saved Wi-Fi settings: %s", esp_err_to_name(err));
        httpd_resp_send_err(
            req, HTTPD_500_INTERNAL_SERVER_ERROR, "Could not load saved Wi-Fi settings");
        return ESP_FAIL;
    }

    if (strcmp(mode_json->valuestring, "AP") == 0)
    {
        settings.mode = WIFI_APP_MODE_AP;
    }
    else if (strcmp(mode_json->valuestring, "STA") == 0)
    {
        settings.mode = WIFI_APP_MODE_STA;
    }
    else
    {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Mode must be AP or STA");
        return ESP_FAIL;
    }

    if (ssid_json != NULL && ssid_json->valuestring[0] != '\0')
    {
        if (strlen(ssid_json->valuestring) >= sizeof(settings.ssid))
        {
            cJSON_Delete(root);
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "SSID must be at most 32 bytes");
            return ESP_FAIL;
        }
        snprintf(settings.ssid, sizeof(settings.ssid), "%s", ssid_json->valuestring);
    }

    bool clear_password = (clear_password_json != NULL && cJSON_IsTrue(clear_password_json));
    if (clear_password)
    {
        settings.password[0] = '\0';
    }
    else if (password_json != NULL && password_json->valuestring[0] != '\0')
    {
        if (strlen(password_json->valuestring) >= sizeof(settings.password))
        {
            cJSON_Delete(root);
            httpd_resp_send_err(
                req, HTTPD_400_BAD_REQUEST, "Router password must be at most 63 bytes");
            return ESP_FAIL;
        }
        snprintf(settings.password, sizeof(settings.password), "%s", password_json->valuestring);
    }

    if (ap_password_json != NULL && ap_password_json->valuestring[0] != '\0')
    {
        size_t ap_len = strlen(ap_password_json->valuestring);
        if (ap_len < 8 || ap_len >= sizeof(settings.ap_password))
        {
            cJSON_Delete(root);
            httpd_resp_send_err(
                req, HTTPD_400_BAD_REQUEST, "Device AP password must be 8-63 bytes");
            return ESP_FAIL;
        }
        snprintf(settings.ap_password,
                 sizeof(settings.ap_password),
                 "%s",
                 ap_password_json->valuestring);
    }
    cJSON_Delete(root);

    err = wifi_settings_save(&settings);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to save Wi-Fi settings: %s", esp_err_to_name(err));
        if (err == ESP_ERR_INVALID_ARG)
        {
            httpd_resp_send_err(
                req,
                HTTPD_400_BAD_REQUEST,
                "STA mode requires an SSID; Wi-Fi passwords must be empty or 8-63 characters");
        }
        else
        {
            httpd_resp_send_err(
                req, HTTPD_500_INTERNAL_SERVER_ERROR, "Could not save Wi-Fi settings");
        }
        return ESP_FAIL;
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"ok\":true,\"message\":\"Wi-Fi settings saved; restarting\"}");
    wifi_schedule_restart(700);
    return ESP_OK;
}
