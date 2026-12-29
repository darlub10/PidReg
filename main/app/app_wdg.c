/**
 * @file app_wdg.c
 * @brief Application watchdog monitoring task health with safe relay shutdown.
 */

#include "app_wdg.h"

#include <stdbool.h>
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/portmacro.h"
#include "esp_log.h"
#include "esp_system.h"
#include "utils_stack.h"
#include "relay_control.h"
#include "nvm_param.h"

#define APP_WDG_MONITOR_PERIOD_MS   200
#define APP_WDG_ALLOWED_MISSED_RUNS 5
#define STACK_CHECK_INTERVAL        150 // Every 30 seconds (at 200ms period)

static const char *TAG = "APP_WDG";

typedef struct
{
    TickType_t last_feed;
    TickType_t expected_period_ticks;
    const char *name;
    bool is_active;
} app_wdg_task_state_t;

static app_wdg_task_state_t s_task_state[APP_WDG_TASK_MAX] = {
    [APP_WDG_TASK_REGULATION] = {.expected_period_ticks = pdMS_TO_TICKS(100),
                                 .name = "regulation_task"},
    [APP_WDG_TASK_LED] = {.expected_period_ticks = pdMS_TO_TICKS(100), .name = "led_task"},
    [APP_WDG_TASK_DISPLAY] = {.expected_period_ticks = pdMS_TO_TICKS(1000), .name = "display_task"},
    [APP_WDG_TASK_TEMP_MEAS] = {.expected_period_ticks = pdMS_TO_TICKS(500),
                                .name = "temp_meas_task"},
    [APP_WDG_TASK_LOG_WS] = {.expected_period_ticks = pdMS_TO_TICKS(1000), .name = "log_ws_task"},
};

static TaskHandle_t s_watchdog_task_handle = NULL;
static portMUX_TYPE s_state_lock = portMUX_INITIALIZER_UNLOCKED;

static void app_wdg_monitor_task(void *arg)
{
    const TickType_t delay_ticks = pdMS_TO_TICKS(APP_WDG_MONITOR_PERIOD_MS);
    STACK_MONITOR_DECLARE(stack_mon);

    while (true)
    {
        vTaskDelay(delay_ticks);
        TickType_t now = xTaskGetTickCount();
        bool fault_detected = false;
        const char *fault_name = NULL;

        portENTER_CRITICAL(&s_state_lock);
        for (int i = 0; i < APP_WDG_TASK_MAX; ++i)
        {
            app_wdg_task_state_t *state = &s_task_state[i];
            if (!state->is_active || state->expected_period_ticks == 0)
            {
                continue;
            }

            TickType_t threshold = state->expected_period_ticks * APP_WDG_ALLOWED_MISSED_RUNS;
            if ((now - state->last_feed) > threshold)
            {
                fault_detected = true;
                fault_name = state->name;
                break;
            }
        }
        portEXIT_CRITICAL(&s_state_lock);

        if (fault_detected)
        {
            ESP_LOGE(TAG,
                     "Watchdog detected stalled task: %s. Making safe and restarting system.",
                     fault_name ? fault_name : "unknown");
            /* Fail safe BEFORE restarting: relay OFF explicitly (the GPIO
             * floats during reset) and persist the fault so /status can
             * report it after reboot (PRD SF-4). */
            relay_set_state(false);
            if (nvm_save_system_fault("WATCHDOG", 3) != ESP_OK)
            {
                ESP_LOGW(TAG, "Failed to persist watchdog fault");
            }
            vTaskDelay(pdMS_TO_TICKS(100));
            esp_restart();
        }

        STACK_MONITOR_CHECK("app_wdg", &stack_mon, STACK_CHECK_INTERVAL);
    }
}

esp_err_t app_wdg_init(void)
{
    if (s_watchdog_task_handle != NULL)
    {
        return ESP_OK;
    }

    TickType_t now = xTaskGetTickCount();
    portENTER_CRITICAL(&s_state_lock);
    for (int i = 0; i < APP_WDG_TASK_MAX; ++i)
    {
        s_task_state[i].last_feed = now;
        s_task_state[i].is_active = false;
    }
    portEXIT_CRITICAL(&s_state_lock);

    BaseType_t res = xTaskCreate(
        app_wdg_monitor_task, "app_wdg", 2048, NULL, tskIDLE_PRIORITY + 1, &s_watchdog_task_handle);
    if (res != pdPASS)
    {
        ESP_LOGE(TAG, "Failed to create watchdog task");
        s_watchdog_task_handle = NULL;
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Application watchdog initialized");
    return ESP_OK;
}

void app_wdg_feed(app_wdg_task_id_t task_id)
{
    if (task_id < 0 || task_id >= APP_WDG_TASK_MAX)
    {
        return;
    }

    TickType_t now = xTaskGetTickCount();
    portENTER_CRITICAL(&s_state_lock);
    s_task_state[task_id].last_feed = now;
    s_task_state[task_id].is_active = true;
    portEXIT_CRITICAL(&s_state_lock);
}
