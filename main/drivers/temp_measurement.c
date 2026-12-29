/**
 * @file temp_measurement.c
 * @brief Temperature sensor measurement module implementation (task-based)
 */

#include "temp_measurement.h"
#include <math.h>
#include "hal_temp_sensor.h"
#include "app_wdg.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "sdkconfig.h"
#include "utils_stack.h"

static const char *TAG = "TEMP_MEAS";

/* Task configuration */
#define TEMP_TASK_STACK_SIZE 3072
#define TEMP_TASK_PRIORITY   5
#define STACK_CHECK_INTERVAL 120 // Check every ~30 seconds (at 250ms per read)

/* EMA weight of the newest sample (Kconfig, percent -> fraction).
 * Same #ifndef fallback pattern as relay_control.c. */
#ifndef CONFIG_TEMP_MEAS_EMA_ALPHA_PERCENT
    #define CONFIG_TEMP_MEAS_EMA_ALPHA_PERCENT 20
#endif
#define TEMP_FILTER_ALPHA ((float)CONFIG_TEMP_MEAS_EMA_ALPHA_PERCENT / 100.0f)

/* Sample period / conversion wait (Kconfig): time between starting a
 * conversion and reading its result. Fall back to the MAX6675 conversion
 * Kconfig (older sdkconfig) and finally to 250 ms so behaviour is unchanged
 * when CONFIG_TEMP_MEAS_SAMPLE_MS is absent. */
#ifndef CONFIG_TEMP_MEAS_SAMPLE_MS
    #ifdef CONFIG_MAX6675_CONVERSION_TIME_MS
        #define CONFIG_TEMP_MEAS_SAMPLE_MS CONFIG_MAX6675_CONVERSION_TIME_MS
    #else
        #define CONFIG_TEMP_MEAS_SAMPLE_MS 250
    #endif
#endif
#define TEMP_MEAS_SAMPLE_PERIOD_MS CONFIG_TEMP_MEAS_SAMPLE_MS

/* Shared state protected by mutex */
static SemaphoreHandle_t temp_mutex = NULL;
static float current_temperature = NAN; // Last filtered temperature (NAN until first success)
static float raw_temperature = NAN;     // Last raw (unfiltered) reading (NAN until first success)
static bool sensor_available = false;
static bool filter_initialized = false; // Track if filter has been initialized with first reading
static TaskHandle_t temp_task_handle = NULL;

/* Validity bookkeeping for temp_snapshot_t, updated by the task under temp_mutex */
static int64_t last_success_us =
    0;                           // esp_timer_get_time() of last success (unused until has_success)
static bool has_success = false; // At least one reading has succeeded
static uint32_t meas_success_count = 0;   // Cumulative successful reads
static uint32_t meas_failed_count = 0;    // Cumulative failed attempts
static uint32_t consecutive_failures = 0; // Failed attempts since last success

/**
 * @brief Background task that continuously measures temperature
 */
static void temp_measurement_task(void *pvParameters)
{
    ESP_LOGI(TAG, "Temperature measurement task started");

    TickType_t last_retry_tick = 0;
    const TickType_t retry_interval = pdMS_TO_TICKS(2000);
    STACK_MONITOR_DECLARE(stack_mon);

    while (1)
    {
        // Feed the application watchdog once per iteration, on every path
        // (including the continue paths below).
        app_wdg_feed(APP_WDG_TASK_TEMP_MEAS);

        TickType_t now = xTaskGetTickCount();

        // Snapshot sensor availability under the mutex; act only on the local.
        bool sensor_avail_snapshot = false;
        xSemaphoreTake(temp_mutex, portMAX_DELAY);
        sensor_avail_snapshot = sensor_available;
        xSemaphoreGive(temp_mutex);

        if (!sensor_avail_snapshot)
        {
            // Periodically retry sensor initialization
            if ((now - last_retry_tick) >= retry_interval)
            {
                last_retry_tick = now;
                ESP_LOGD(TAG, "Sensor unavailable - retrying init");
                if (temp_sensor_init() == ESP_OK)
                {
                    xSemaphoreTake(temp_mutex, portMAX_DELAY);
                    sensor_available = true;
                    filter_initialized = false; // Reset filter on sensor reinit
                    // consecutive_failures is intentionally NOT reset here:
                    // it resets on the next successful read, and the snapshot
                    // valid formula keeps it invalid until then if the
                    // failure threshold was reached. A failed reinit leaves
                    // sensor_available false, so the snapshot is invalid at once.
                    xSemaphoreGive(temp_mutex);
                    ESP_LOGI(TAG, "Temperature sensor reinitialized");
                }
            }
            vTaskDelay(pdMS_TO_TICKS(500)); // Wait before next check
            continue;
        }

        // Start temperature conversion
        esp_err_t ret = temp_sensor_start_conversion();
        if (ret != ESP_OK)
        {
            ESP_LOGW(TAG, "Failed to start conversion: %s", esp_err_to_name(ret));
            xSemaphoreTake(temp_mutex, portMAX_DELAY);
            // Hysteresis: keep the last-good filtered value/filter state and
            // keep sensor_available true through transient 1-2 failure
            // glitches (snapshot stays valid, see TEMP_SENSOR_FAILURES_BEFORE_INVALID);
            // only drop availability - entering the reinit retry path above -
            // once consecutive failures reach the threshold. The filter is
            // reset only after a successful re-init in that retry path.
            meas_failed_count++;
            consecutive_failures++;
            if (consecutive_failures >= TEMP_SENSOR_FAILURES_BEFORE_INVALID)
            {
                sensor_available = false;
            }
            xSemaphoreGive(temp_mutex);
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        // Wait for conversion to complete (conversion wait / sample period)
        vTaskDelay(pdMS_TO_TICKS(TEMP_MEAS_SAMPLE_PERIOD_MS));

        // Read temperature result
        float new_temp;
        ret = temp_sensor_read_result(&new_temp);
        if (ret == ESP_OK)
        {
            // Apply EMA filter to smooth noisy readings and update the
            // validity bookkeeping, all under the mutex.
            float filtered_snapshot = NAN;
            uint32_t success_snapshot = 0;
            uint32_t failed_snapshot = 0;
            bool filter_just_initialized = false;

            xSemaphoreTake(temp_mutex, portMAX_DELAY);

            raw_temperature = new_temp;

            if (!filter_initialized)
            {
                // Initialize filter with first measurement
                current_temperature = new_temp;
                filter_initialized = true;
                filter_just_initialized = true;
            }
            else
            {
                // Apply Exponential Moving Average (EMA) filter
                // filtered = alpha * new_reading + (1 - alpha) * previous_filtered
                current_temperature = (TEMP_FILTER_ALPHA * new_temp) +
                                      ((1.0f - TEMP_FILTER_ALPHA) * current_temperature);
            }

            meas_success_count++;
            consecutive_failures = 0;
            has_success = true;
            last_success_us = esp_timer_get_time();

            filtered_snapshot = current_temperature;
            success_snapshot = meas_success_count;
            failed_snapshot = meas_failed_count;
            xSemaphoreGive(temp_mutex);

            if (filter_just_initialized)
            {
                ESP_LOGI(TAG, "Temperature filter initialized: %.1fC", new_temp);
            }

            // Log periodically (every 60 successful reads ~= every 15 seconds at 250ms interval)
            if (success_snapshot % 60 == 0)
            {
                ESP_LOGD(TAG,
                         "Temp: raw=%.2f filtered=%.2f [ok: %lu, fail: %lu]",
                         new_temp,
                         filtered_snapshot,
                         success_snapshot,
                         failed_snapshot);
            }
        }
        else
        {
            ESP_LOGW(TAG, "Failed to read temperature: %s", esp_err_to_name(ret));
            xSemaphoreTake(temp_mutex, portMAX_DELAY);
            // Hysteresis as in the start-conversion failure path: keep the
            // last-good value/filter and availability through 1-2 transient
            // failures; drop availability only at the failure threshold so
            // the reinit retry path (which resets the filter) takes over.
            meas_failed_count++;
            consecutive_failures++;
            if (consecutive_failures >= TEMP_SENSOR_FAILURES_BEFORE_INVALID)
            {
                sensor_available = false;
            }
            xSemaphoreGive(temp_mutex);
        }

        STACK_MONITOR_CHECK("temp_meas", &stack_mon, STACK_CHECK_INTERVAL);
    }
}

bool temp_measurement_init(void)
{
    ESP_LOGI(TAG, "Initializing temperature measurement module");

    // Create mutex for protecting shared data
    temp_mutex = xSemaphoreCreateMutex();
    if (temp_mutex == NULL)
    {
        ESP_LOGE(TAG, "Failed to create temperature mutex");
        return false;
    }

    // Check if sensor is available; publish it under the mutex like every
    // other write of shared state (the task is not created yet, but keep
    // the locking discipline uniform so no unlocked access can creep in).
    {
        bool available = temp_sensor_is_available();
        xSemaphoreTake(temp_mutex, portMAX_DELAY);
        sensor_available = available;
        xSemaphoreGive(temp_mutex);

        if (available)
        {
            ESP_LOGI(TAG, "Temperature sensor available");
        }
        else
        {
            ESP_LOGW(TAG, "Temperature sensor NOT available - will retry");
        }
    }

    // Create background task
    BaseType_t task_created = xTaskCreate(temp_measurement_task,
                                          "temp_meas",
                                          TEMP_TASK_STACK_SIZE,
                                          NULL,
                                          TEMP_TASK_PRIORITY,
                                          &temp_task_handle);

    if (task_created != pdPASS)
    {
        ESP_LOGE(TAG, "Failed to create temperature measurement task");
        vSemaphoreDelete(temp_mutex);
        temp_mutex = NULL;
        return false;
    }

    ESP_LOGI(TAG, "Temperature measurement task created");
    return true;
}

bool temp_measurement_get_snapshot(temp_snapshot_t *out)
{
    if (out == NULL)
    {
        return false;
    }

    // Default to the "never read successfully" snapshot.
    out->temp_c = NAN;
    out->raw_c = NAN;
    out->valid = false;
    out->age_ms = UINT32_MAX;
    out->consecutive_failures = 0;
    out->success_count = 0;
    out->failed_count = 0;

    if (temp_mutex == NULL)
    {
        return false;
    }

    // Copy live state under the mutex, then derive age/validity from locals.
    float temp_snapshot = NAN;
    float raw_snapshot = NAN;
    bool available_snapshot = false;
    bool has_success_snapshot = false;
    int64_t last_success_snapshot_us = 0;
    uint32_t consecutive_snapshot = 0;
    uint32_t success_snapshot = 0;
    uint32_t failed_snapshot = 0;

    xSemaphoreTake(temp_mutex, portMAX_DELAY);
    temp_snapshot = current_temperature;
    raw_snapshot = raw_temperature;
    available_snapshot = sensor_available;
    has_success_snapshot = has_success;
    last_success_snapshot_us = last_success_us;
    consecutive_snapshot = consecutive_failures;
    success_snapshot = meas_success_count;
    failed_snapshot = meas_failed_count;
    xSemaphoreGive(temp_mutex);

    uint32_t age_ms = UINT32_MAX;
    if (has_success_snapshot)
    {
        int64_t age_us = esp_timer_get_time() - last_success_snapshot_us;
        if (age_us < 0)
        {
            age_us = 0;
        }
        int64_t age_ms_64 = (age_us / 1000);
        age_ms = (age_ms_64 > (int64_t)UINT32_MAX) ? UINT32_MAX : (uint32_t)age_ms_64;
    }

    out->temp_c = temp_snapshot;
    out->raw_c = raw_snapshot;
    // Hysteresis (see temp_measurement.h): 1-2 consecutive failures keep
    // valid true with the last-good values; invalid at the failure
    // threshold, at the max age, before the first success, or when the
    // sensor is unavailable (failed init/reinit, or threshold reached).
    out->valid = available_snapshot && has_success_snapshot &&
                 (age_ms < TEMP_SENSOR_VALID_MAX_AGE_MS) &&
                 (consecutive_snapshot < TEMP_SENSOR_FAILURES_BEFORE_INVALID);
    out->age_ms = age_ms;
    out->consecutive_failures = consecutive_snapshot;
    out->success_count = success_snapshot;
    out->failed_count = failed_snapshot;

    return true;
}

float temp_measurement_get_temp(void)
{
    temp_snapshot_t snapshot;

    // Snapshot temp_c is NAN if no reading has ever succeeded (including
    // when the module is not initialized yet).
    (void)temp_measurement_get_snapshot(&snapshot);
    return snapshot.temp_c;
}

bool temp_measurement_is_available(void)
{
    if (temp_mutex == NULL)
    {
        return false;
    }

    bool available;
    xSemaphoreTake(temp_mutex, portMAX_DELAY);
    available = sensor_available;
    xSemaphoreGive(temp_mutex);

    return available;
}

float temp_measurement_get_raw_temp(void)
{
    temp_snapshot_t snapshot;

    // Snapshot raw_c is NAN if no reading has ever succeeded (including
    // when the module is not initialized yet).
    (void)temp_measurement_get_snapshot(&snapshot);
    return snapshot.raw_c;
}
