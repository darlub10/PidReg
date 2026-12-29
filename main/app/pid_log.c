/**
 * @file pid_log.c
 * @brief Lock-safe ring buffer for PID telemetry batches.
 */

#include "pid_log.h"
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "esp_timer.h"
#include "esp_log.h"

#define PID_LOG_BATCH_INTERVAL_MS 1000U

static const char *TAG = "PID_LOG";

static pid_log_sample_t s_buffer[PID_LOG_BUFFER_CAPACITY];
static size_t s_head = 0;
static size_t s_tail = 0;
static size_t s_count = 0;
static uint32_t s_seq = 0;
static uint32_t s_dropped_count = 0;
static bool s_initialized = false;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;

esp_err_t pid_log_init(void)
{
    taskENTER_CRITICAL(&s_lock);
    s_head = 0;
    s_tail = 0;
    s_count = 0;
    s_seq = 0;
    s_dropped_count = 0;
    s_initialized = true;
    taskEXIT_CRITICAL(&s_lock);
    ESP_LOGI(TAG, "PID log buffer initialized (%u samples)", (unsigned int)PID_LOG_BUFFER_CAPACITY);
    return ESP_OK;
}

void pid_log_capture(const pid_log_raw_sample_t *raw_sample)
{
    if (!s_initialized || raw_sample == NULL)
    {
        return;
    }

    pid_log_sample_t sample = {0};
    sample.ts_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
    sample.temp_c = raw_sample->measured_c;
    sample.regulating = raw_sample->regulating;
    sample.step_test = raw_sample->step_test;
    sample.duty_percent = raw_sample->duty_percent;
    sample.setpoint_c = raw_sample->setpoint_c;

    taskENTER_CRITICAL(&s_lock);
    s_buffer[s_head] = sample;
    s_head = (s_head + 1U) % PID_LOG_BUFFER_CAPACITY;
    if (s_count == PID_LOG_BUFFER_CAPACITY)
    {
        s_tail = (s_tail + 1U) % PID_LOG_BUFFER_CAPACITY;
        s_dropped_count++;
    }
    else
    {
        s_count++;
    }
    taskEXIT_CRITICAL(&s_lock);
}

bool pid_log_pop_batch(pid_log_batch_t *batch_out)
{
    if (!s_initialized || batch_out == NULL)
    {
        return false;
    }

    taskENTER_CRITICAL(&s_lock);
    if (s_count == 0U)
    {
        taskEXIT_CRITICAL(&s_lock);
        return false;
    }

    size_t take = s_count;
    if (take > PID_LOG_BATCH_MAX_SAMPLES)
    {
        take = PID_LOG_BATCH_MAX_SAMPLES;
    }

    batch_out->timestamp_ms = s_buffer[s_tail].ts_ms;
    batch_out->count = take;
    batch_out->seq = ++s_seq;

    for (size_t i = 0; i < take; ++i)
    {
        size_t idx = (s_tail + i) % PID_LOG_BUFFER_CAPACITY;
        batch_out->samples[i] = s_buffer[idx];
    }

    s_tail = (s_tail + take) % PID_LOG_BUFFER_CAPACITY;
    s_count -= take;
    taskEXIT_CRITICAL(&s_lock);
    return true;
}

bool pid_log_has_samples(void)
{
    bool has_data = false;
    taskENTER_CRITICAL(&s_lock);
    has_data = (s_count > 0U);
    taskEXIT_CRITICAL(&s_lock);
    return has_data;
}

uint32_t pid_log_dropped_count(void)
{
    uint32_t dropped = 0;
    taskENTER_CRITICAL(&s_lock);
    dropped = s_dropped_count;
    taskEXIT_CRITICAL(&s_lock);
    return dropped;
}
