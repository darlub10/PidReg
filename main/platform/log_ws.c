/**
 * @file log_ws.c
 * @brief WebSocket /log telemetry streaming endpoint.
 */

#include "log_ws.h"

#include <string.h>
#include <stdio.h>

#include "sdkconfig.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_http_server.h"
#include "cJSON.h"

#include "pid_log.h"
#include "app_wdg.h"
#include "nvm_param.h"
#include "utils_stack.h"

#if !defined(CONFIG_HTTPD_WS_SUPPORT) || !CONFIG_HTTPD_WS_SUPPORT

esp_err_t pid_log_ws_register(httpd_handle_t server)
{
    (void)server;
    ESP_LOGE("PID_LOG_WS", "CONFIG_HTTPD_WS_SUPPORT must be enabled for /log WebSocket");
    return ESP_ERR_NOT_SUPPORTED;
}

#else

    #define LOG_WS_TASK_STACK     5120
    #define LOG_WS_TASK_PRIO      4
    #define LOG_WS_URI            "/log"
    #define LOG_WS_BATCH_CAPACITY 2048
    #define LOG_WS_CMD_MAX_LEN    512
    #define STACK_CHECK_INTERVAL  30 // Every 30 seconds

static const char *TAG = "PID_LOG_WS";

static httpd_handle_t s_server = NULL;
static TaskHandle_t s_task = NULL;
static int s_client_fd = -1;
static portMUX_TYPE s_client_lock = portMUX_INITIALIZER_UNLOCKED;
static esp_err_t log_ws_handler(httpd_req_t *req);
    #ifdef CONFIG_HTTPD_WS_POST_HANDSHAKE_CB_SUPPORT
static esp_err_t log_ws_post_handshake_cb(httpd_req_t *req);
    #endif
static void log_ws_task(void *arg);

static void clear_client_fd(int fd_to_clear);
static void set_client_fd(int new_fd);
static int get_client_fd(void);

static const httpd_uri_t s_log_ws_uri = {
    .uri = LOG_WS_URI,
    .method = HTTP_GET,
    .handler = log_ws_handler,
    .user_ctx = NULL,
    #if defined(CONFIG_HTTPD_WS_SUPPORT) && CONFIG_HTTPD_WS_SUPPORT
    .is_websocket = true,
    .handle_ws_control_frames = true,
        #ifdef CONFIG_HTTPD_WS_POST_HANDSHAKE_CB_SUPPORT
    .ws_post_handshake_cb = log_ws_post_handshake_cb,
        #endif
    #endif
};

static void close_ws_fd_if_active(int fd)
{
    if (fd >= 0 && s_server && httpd_ws_get_fd_info(s_server, fd) == HTTPD_WS_CLIENT_WEBSOCKET)
    {
        httpd_sess_trigger_close(s_server, fd);
    }
}

static void clear_client_fd(int fd_to_clear)
{
    int fd_to_close = -1;
    taskENTER_CRITICAL(&s_client_lock);
    if (s_client_fd >= 0 && (fd_to_clear == -1 || s_client_fd == fd_to_clear))
    {
        fd_to_close = s_client_fd;
        s_client_fd = -1;
    }
    taskEXIT_CRITICAL(&s_client_lock);

    close_ws_fd_if_active(fd_to_close);
}

static void set_client_fd(int new_fd)
{
    int old_fd = -1;
    taskENTER_CRITICAL(&s_client_lock);
    if (s_client_fd >= 0 && s_client_fd != new_fd)
    {
        old_fd = s_client_fd;
    }
    s_client_fd = new_fd;
    taskEXIT_CRITICAL(&s_client_lock);

    close_ws_fd_if_active(old_fd);
}

static int get_client_fd(void)
{
    int fd = -1;
    taskENTER_CRITICAL(&s_client_lock);
    fd = s_client_fd;
    taskEXIT_CRITICAL(&s_client_lock);
    return fd;
}

/* Request handlers send in their request context; the telemetry task queues
 * its send through the HTTP server and waits until the payload is consumed. */
static esp_err_t ws_send_frame(httpd_req_t *req, httpd_ws_frame_t *frame)
{
    if (!frame)
    {
        return ESP_ERR_INVALID_ARG;
    }

    if (req)
    {
        esp_err_t err = httpd_ws_send_frame(req, frame);
        if (err != ESP_OK)
        {
            int fd = httpd_req_to_sockfd(req);
            ESP_LOGW(TAG, "Failed to send WS frame (%s), dropping client", esp_err_to_name(err));
            clear_client_fd(fd);
        }
        return err;
    }

    int fd = get_client_fd();
    if (fd < 0 || !s_server)
    {
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = httpd_ws_send_data(s_server, fd, frame);
    if (err != ESP_OK)
    {
        ESP_LOGW(TAG, "Failed to send WS frame (%s), dropping client", esp_err_to_name(err));
        clear_client_fd(fd);
    }
    return err;
}

static esp_err_t ws_send_payload(httpd_req_t *req, const char *payload, size_t len)
{
    if (!payload || len == 0)
    {
        return ESP_ERR_INVALID_ARG;
    }

    httpd_ws_frame_t frame = {
        .type = HTTPD_WS_TYPE_TEXT,
        .payload = (uint8_t *)payload,
        .len = len,
        .final = true,
        .fragmented = false,
    };

    return ws_send_frame(req, &frame);
}

static esp_err_t send_error_frame(httpd_req_t *req, const char *code, const char *detail)
{
    cJSON *root = cJSON_CreateObject();
    if (!root)
    {
        return ESP_ERR_NO_MEM;
    }
    cJSON_AddStringToObject(root, "type", "error");
    cJSON_AddStringToObject(root, "code", code ? code : "unknown");
    cJSON_AddStringToObject(root, "detail", detail ? detail : "");

    char *payload = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!payload)
    {
        return ESP_ERR_NO_MEM;
    }
    esp_err_t err = ws_send_payload(req, payload, strlen(payload));
    cJSON_free(payload);
    return err;
}

static esp_err_t send_ack_frame(httpd_req_t *req, const char *ack_type)
{
    if (!ack_type)
    {
        return ESP_ERR_INVALID_ARG;
    }
    char payload[64];
    int written =
        snprintf(payload, sizeof(payload), "{\"type\":\"%s\",\"status\":\"ok\"}", ack_type);
    if (written <= 0 || written >= (int)sizeof(payload))
    {
        ESP_LOGW(TAG, "Ack frame truncated, dropping");
        return ESP_ERR_INVALID_SIZE;
    }
    return ws_send_payload(req, payload, (size_t)written);
}

static size_t format_payload_preview(const uint8_t *data, size_t len, char *out, size_t out_size)
{
    if (!out || out_size == 0)
    {
        return 0;
    }

    out[0] = '\0';
    if (!data || len == 0)
    {
        return 0;
    }

    // Format as a safe, mostly-printable preview: ASCII as-is, others as \xNN.
    // Keep it short to avoid log spam.
    size_t used = 0;
    const size_t max_bytes = 64;
    const size_t n = (len > max_bytes) ? max_bytes : len;
    for (size_t i = 0; i < n && used + 1 < out_size; ++i)
    {
        const uint8_t c = data[i];
        if (c >= 0x20 && c <= 0x7E)
        {
            if (used + 1 >= out_size)
            {
                break;
            }
            out[used++] = (char)c;
            out[used] = '\0';
        }
        else
        {
            if (used + 4 >= out_size)
            {
                break;
            }
            int written = snprintf(out + used, out_size - used, "\\x%02X", (unsigned int)c);
            if (written <= 0)
            {
                break;
            }
            used += (size_t)written;
        }
    }

    if (len > max_bytes)
    {
        // Append the ellipsis only if it plus the NUL terminator fit.
        const char *ellipsis = "...";
        const size_t ellipsis_len = strlen(ellipsis);
        if (used < out_size && ellipsis_len < out_size - used)
        {
            memcpy(out + used, ellipsis, ellipsis_len);
            used += ellipsis_len;
            out[used] = '\0';
        }
    }

    return used;
}

static esp_err_t process_command(httpd_req_t *req, const char *json_payload, size_t json_len)
{
    if (!json_payload)
    {
        return ESP_ERR_INVALID_ARG;
    }

    cJSON *root = cJSON_Parse(json_payload);
    if (!root)
    {
        char preview[192];
        format_payload_preview((const uint8_t *)json_payload, json_len, preview, sizeof(preview));
        ESP_LOGW(TAG, "Failed to parse command JSON (len=%u): %s", (unsigned int)json_len, preview);
        return send_error_frame(req, "bad_json", "Unable to parse command");
    }

    const cJSON *type = cJSON_GetObjectItem(root, "type");
    if (!cJSON_IsString(type))
    {
        cJSON_Delete(root);
        return send_error_frame(req, "missing_type", "Command missing 'type'");
    }

    esp_err_t err = ESP_OK;
    if (strcmp(type->valuestring, "ack") == 0)
    {
        // No action required (device already dropped batches after send)
    }
    else if (strcmp(type->valuestring, "set_logging") == 0)
    {
        const cJSON *interval = cJSON_GetObjectItem(root, "interval_ms");
        // Round to the nearest millisecond instead of truncating via
        // (int)valuedouble (which also truncates x.9 values and is UB for
        // out-of-int-range doubles). Guards run before any cast and reject
        // NaN/inf (all comparisons false), keeping the wire protocol
        // unchanged: only an interval that rounds to 1000 ms is accepted.
        bool interval_ok = true;
        if (interval && cJSON_IsNumber(interval))
        {
            const double requested_ms = interval->valuedouble;
            interval_ok = (requested_ms >= 999.5 && requested_ms < 1000.5);
        }
        if (!interval_ok)
        {
            err = send_error_frame(req, "unsupported_interval", "Only 1000 ms interval supported");
        }
        else
        {
            err = send_ack_frame(req, "set_logging");
        }
    }
    else if (strcmp(type->valuestring, "request_resend") == 0)
    {
        err = send_error_frame(req, "no_persistence", "Device does not retain past batches");
    }
    else
    {
        err = send_error_frame(req, "unknown_command", type->valuestring);
    }

    cJSON_Delete(root);
    return err;
}

/* Single-task constraint: this scratch buffer is only used by
 * send_batch_frame(), which is only called from log_ws_task(). Do not
 * call send_batch_frame() from any other task (e.g. the HTTP handler)
 * without adding locking or making the buffer per-call/stack based. */
static char s_batch_payload[LOG_WS_BATCH_CAPACITY];

static esp_err_t send_batch_frame(const pid_log_batch_t *batch)
{
    if (!batch || batch->count == 0)
    {
        return ESP_OK;
    }

    size_t used = 0;
    const pid_log_sample_t *last_sample = &batch->samples[batch->count - 1];
    const bool regulating = last_sample->regulating;
    const bool step_test = last_sample->step_test;
    const uint8_t duty_percent = last_sample->duty_percent;
    const float setpoint_c = last_sample->setpoint_c;
    int written = snprintf(s_batch_payload,
                           LOG_WS_BATCH_CAPACITY,
                           "{\"type\":\"temp_batch\",\"seq\":%lu,\"regulating\":%s,\"step_test\":%"
                           "s,\"duty\":%u,\"setpoint_c\":%.2f,\"samples\":[",
                           (unsigned long)batch->seq,
                           regulating ? "true" : "false",
                           step_test ? "true" : "false",
                           (unsigned int)duty_percent,
                           (double)setpoint_c);
    if (written < 0 || (size_t)written >= LOG_WS_BATCH_CAPACITY)
    {
        return ESP_ERR_NO_MEM;
    }
    used = (size_t)written;

    for (size_t i = 0; i < batch->count; ++i)
    {
        const pid_log_sample_t *s = &batch->samples[i];
        uint32_t ts_ms = s->ts_ms;
        float temp_c = s->temp_c;
        written = snprintf(s_batch_payload + used,
                           LOG_WS_BATCH_CAPACITY - used,
                           "%s{\"ts_ms\":%lu,\"temp_c\":%.2f}",
                           (i == 0) ? "" : ",",
                           (unsigned long)ts_ms,
                           (double)temp_c);
        if (written < 0 || (size_t)written >= LOG_WS_BATCH_CAPACITY - used)
        {
            return ESP_ERR_NO_MEM;
        }
        used += (size_t)written;
    }

    if (used + 2 >= LOG_WS_BATCH_CAPACITY)
    {
        return ESP_ERR_NO_MEM;
    }
    s_batch_payload[used++] = ']';
    s_batch_payload[used++] = '}';
    s_batch_payload[used] = '\0';

    return ws_send_payload(NULL, s_batch_payload, used);
}

static esp_err_t handle_client_connected(httpd_req_t *req)
{
    int fd = httpd_req_to_sockfd(req);
    set_client_fd(fd);
    ESP_LOGI(TAG, "WebSocket client connected (fd=%d)", fd);

    char payload[96];
    int written = snprintf(payload,
                           sizeof(payload),
                           "{\"type\":\"info\",\"code\":\"no_persistence\",\"dropped\":%lu}",
                           (unsigned long)pid_log_dropped_count());
    if (written <= 0 || written >= (int)sizeof(payload))
    {
        ESP_LOGW(TAG, "Persistence notice truncated, dropping");
        return ESP_OK;
    }
    return ws_send_payload(req, payload, (size_t)written);
}

    #ifdef CONFIG_HTTPD_WS_POST_HANDSHAKE_CB_SUPPORT
static esp_err_t log_ws_post_handshake_cb(httpd_req_t *req)
{
    return handle_client_connected(req);
}
    #endif

static esp_err_t log_ws_handler(httpd_req_t *req)
{
    if (req->method == HTTP_GET)
    {
        // On ESP-IDF v5.x, the handler is invoked on the HTTP GET upgrade handshake.
        // On ESP-IDF v6.x, log_ws_post_handshake_cb handles this instead.
        return handle_client_connected(req);
    }

    httpd_ws_frame_t frame = {
        .type = HTTPD_WS_TYPE_TEXT,
        .payload = NULL,
        .len = 0,
    };

    esp_err_t err = httpd_ws_recv_frame(req, &frame, 0);
    if (err != ESP_OK)
    {
        return err;
    }

    if (frame.type == HTTPD_WS_TYPE_CLOSE)
    {
        int fd = httpd_req_to_sockfd(req);
        clear_client_fd(fd);
        ESP_LOGI(TAG, "WebSocket client closed (fd=%d)", fd);
        return ESP_OK;
    }

    if (frame.len >= LOG_WS_CMD_MAX_LEN)
    {
        ESP_LOGW(TAG, "Command frame too large (%u bytes)", (unsigned int)frame.len);
        send_error_frame(req, "command_too_large", "Command exceeds buffer");
        int fd = httpd_req_to_sockfd(req);
        clear_client_fd(fd);
        return ESP_ERR_INVALID_SIZE;
    }

    // Fallback registration if built without CONFIG_HTTPD_WS_POST_HANDSHAKE_CB_SUPPORT on IDF v6.x.
    int req_fd = httpd_req_to_sockfd(req);
    if (get_client_fd() != req_fd)
    {
        set_client_fd(req_fd);
        ESP_LOGI(TAG, "WebSocket client registered on frame (fd=%d)", req_fd);
    }

    if (frame.len == 0)
    {
        // Control frames (PING/PONG) may be empty; ignore unless we need to respond.
        if (frame.type == HTTPD_WS_TYPE_PING)
        {
            httpd_ws_frame_t pong = {
                .type = HTTPD_WS_TYPE_PONG,
                .payload = NULL,
                .len = 0,
                .final = true,
                .fragmented = false,
            };
            return ws_send_frame(req, &pong);
        }
        return ESP_OK;
    }

    size_t cmd_len = frame.len;
    char cmd_buf[LOG_WS_CMD_MAX_LEN];
    frame.payload = (uint8_t *)cmd_buf;

    err = httpd_ws_recv_frame(req, &frame, cmd_len);
    if (err == ESP_OK)
    {
        size_t actual_len = frame.len;
        if (actual_len >= LOG_WS_CMD_MAX_LEN)
        {
            actual_len = LOG_WS_CMD_MAX_LEN - 1U;
        }
        cmd_buf[actual_len] = '\0';

        // With handle_ws_control_frames=true, we can receive ping/pong frames here.
        if (frame.type == HTTPD_WS_TYPE_PING)
        {
            httpd_ws_frame_t pong = {
                .type = HTTPD_WS_TYPE_PONG,
                .payload = (uint8_t *)cmd_buf,
                .len = actual_len,
                .final = true,
                .fragmented = false,
            };
            return ws_send_frame(req, &pong);
        }

        if (frame.type == HTTPD_WS_TYPE_PONG)
        {
            return ESP_OK;
        }

        if (frame.type != HTTPD_WS_TYPE_TEXT)
        {
            // Ignore binary/continuation frames; only text JSON commands are supported.
            return ESP_OK;
        }

        return process_command(req, (const char *)cmd_buf, actual_len);
    }
    return err;
}

static void log_ws_task(void *arg)
{
    pid_log_batch_t batch;
    STACK_MONITOR_DECLARE(stack_mon);

    while (1)
    {
        vTaskDelay(pdMS_TO_TICKS(1000));
        while (pid_log_pop_batch(&batch))
        {
            if (get_client_fd() < 0)
            {
                continue; // Drop batch when no client is connected
            }
            if (send_batch_frame(&batch) != ESP_OK)
            {
                break;
            }
        }

        app_wdg_feed(APP_WDG_TASK_LOG_WS);
        STACK_MONITOR_CHECK("pid_log_ws", &stack_mon, STACK_CHECK_INTERVAL);
    }
}

esp_err_t pid_log_ws_register(httpd_handle_t server)
{
    if (!server)
    {
        return ESP_ERR_INVALID_ARG;
    }

    s_server = server;
    esp_err_t err = httpd_register_uri_handler(server, &s_log_ws_uri);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to register /log WebSocket handler: %s", esp_err_to_name(err));
        return err;
    }

    if (s_task == NULL)
    {
        BaseType_t created = xTaskCreate(
            log_ws_task, "pid_log_ws", LOG_WS_TASK_STACK, NULL, LOG_WS_TASK_PRIO, &s_task);
        if (created != pdPASS)
        {
            ESP_LOGE(TAG, "Failed to create PID log WS task");
            return ESP_FAIL;
        }
    }
    ESP_LOGI(TAG, "PID log WebSocket registered at %s", LOG_WS_URI);
    return ESP_OK;
}

#endif /* CONFIG_HTTPD_WS_SUPPORT */
