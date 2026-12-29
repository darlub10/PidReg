/**
 * @file relay_control.c
 * @brief Relay control module implementation
 *
 * Provides GPIO control for relay switching. The pin comes from Kconfig
 * (CONFIG_RELAY_GPIO_PIN, default 11). Polarity is selected by
 * CONFIG_RELAY_ACTIVE_HIGH: defined => ON drives the pin HIGH (1),
 * otherwise ON drives the pin LOW (0, e.g. active-LOW relay boards).
 */

#include "sdkconfig.h"

#ifndef CONFIG_RELAY_GPIO_PIN
    #define CONFIG_RELAY_GPIO_PIN 11
#endif

#include <stdatomic.h>

#include "relay_control.h"
#include "driver/gpio.h"
#include "esp_log.h"

static const char *TAG = "RELAY_CTRL";

/* Relay polarity levels derived from CONFIG_RELAY_ACTIVE_HIGH */
#ifdef CONFIG_RELAY_ACTIVE_HIGH
    #define RELAY_ON_LEVEL 1
#else
    #define RELAY_ON_LEVEL 0
#endif
#define RELAY_OFF_LEVEL (RELAY_ON_LEVEL ? 0 : 1)

/* Track current relay state. _Atomic (not a mutex) because the emergency-OFF
 * writers must never block: the watchdog (app_wdg) and temp_reg's FAULT path
 * call relay_set_state(false) as the emergency off, potentially while the
 * regulation task is stalled holding its state mutex. A plain bool would be
 * a data race between reg_task (PWM drive), app_wdg/http/menu (via
 * temp_reg stop/fault) and led_task (reader); the atomic makes the state
 * itself race-free and lock-free for every caller. The GPIO write + state
 * store in relay_set_state() remain last-writer-wins under truly concurrent
 * opposing calls - acceptable here because the emergency-OFF writers are by
 * design the final word (the watchdog restarts the chip immediately after;
 * the next 100 ms tick would re-drive a running PWM anyway). */
static _Atomic bool relay_state = false;

esp_err_t relay_control_init(void)
{
    ESP_LOGI(TAG, "Initializing relay control on GPIO %d", RELAY_GPIO_PIN);

    // Configure GPIO as output
    gpio_config_t io_conf = {.pin_bit_mask = (1ULL << RELAY_GPIO_PIN),
                             .mode = GPIO_MODE_OUTPUT,
                             .pull_up_en = GPIO_PULLUP_DISABLE,
                             .pull_down_en = GPIO_PULLDOWN_DISABLE,
                             .intr_type = GPIO_INTR_DISABLE};

    esp_err_t ret = gpio_config(&io_conf);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to configure relay GPIO: %s", esp_err_to_name(ret));
        return ret;
    }

    // Set initial state to OFF (inactive level for the configured polarity)
    gpio_set_level(RELAY_GPIO_PIN, RELAY_OFF_LEVEL);
    atomic_store(&relay_state, false);

    ESP_LOGI(TAG, "Relay control initialized - initial state: OFF");
    return ESP_OK;
}

void relay_set_state(bool state)
{
    if (state != atomic_load(&relay_state))
    {
        gpio_set_level(RELAY_GPIO_PIN, state ? RELAY_ON_LEVEL : RELAY_OFF_LEVEL);
        atomic_store(&relay_state, state);
        ESP_LOGI(TAG, "Relay state changed: %s", state ? "ON" : "OFF");
    }
}

bool relay_get_state(void)
{
    return atomic_load(&relay_state);
}
