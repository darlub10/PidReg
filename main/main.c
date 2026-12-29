// main.c - application entry point: Wi-Fi, hardware init, tasks.
// Boot order matters for safety: the relay (heater output) is forced OFF
// and the temperature sensor initialised BEFORE Wi-Fi/LED/OLED come up,
// so the heater output is never left to float during a long init sequence.
#include <string.h>
#include <math.h>
#include <inttypes.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_log.h"
#include "http_serv.h"
#include "wifi.h"
#include "temp_reg.h"
#include "hal_temp_sensor.h"
#include "nvm_param.h"
#ifdef CONFIG_LED_ENABLE
    #include "led_control.h"
#endif
#ifdef CONFIG_OLED_ENABLE
    #include "oled_display.h"
    #include "app_menu.h"
#endif
#include "relay_control.h"
#include "app_wdg.h"
#include "pid_log.h"
#include "utils_stack.h"

static const char *TAG = "ESP32C6-AP-HTTP";

// Stack monitoring interval (calls between checks)
#define STACK_CHECK_INTERVAL_REG     300 // 300 * 100ms = 30s
#define STACK_CHECK_INTERVAL_LED     300 // 300 * 100ms = 30s
#define STACK_CHECK_INTERVAL_DISPLAY 30  // ~30s (variable delay)

static void regulation_task(void *arg)
{
    (void)arg;
    STACK_MONITOR_DECLARE(stack_mon);
    const TickType_t period = pdMS_TO_TICKS(100); // PID tick: 100 ms
    TickType_t last_wake = xTaskGetTickCount();
    for (;;)
    {
        regulation_tick();
        app_wdg_feed(APP_WDG_TASK_REGULATION);
        // Delay-until keeps the tick period exact (PID dt assumes 100 ms),
        // unlike vTaskDelay which adds the work time on top.
        vTaskDelayUntil(&last_wake, period);
        STACK_MONITOR_CHECK("reg_task", &stack_mon, STACK_CHECK_INTERVAL_REG);
    }
}

#ifdef CONFIG_LED_ENABLE
static void led_update_task(void *arg)
{
    (void)arg;
    STACK_MONITOR_DECLARE(stack_mon);
    for (;;)
    {
        bool is_active = is_regulation_active();
        uint8_t last_pwm_output = get_last_pwm_output();

        if (is_active)
        {
            bool pwm_active = relay_get_state();
            led_pwm_update_from_pid(last_pwm_output, pwm_active);
        }
        else
        {
            led_rgb_set_color(0, 255, 0);
            led_pwm_off();
        }

        app_wdg_feed(APP_WDG_TASK_LED);
        vTaskDelay(pdMS_TO_TICKS(100));

        STACK_MONITOR_CHECK("led_task", &stack_mon, STACK_CHECK_INTERVAL_LED);
    }
}
#endif /* CONFIG_LED_ENABLE */

#ifdef CONFIG_OLED_ENABLE
static void display_update_task(void *arg)
{
    (void)arg;
    char line1[MENU_LINE_MAX], line2[MENU_LINE_MAX], line3[MENU_LINE_MAX], line4[MENU_LINE_MAX];
    _Static_assert(sizeof(line1) >= MENU_LINE_MAX, "menu line buffers too small");
    STACK_MONITOR_DECLARE(stack_mon);

    for (;;)
    {
        menu_poll();

        /* One snapshot for the whole status frame (no torn reads). */
        regulation_status_snapshot_t rsnap;
        bool have_reg = regulation_get_status_snapshot(&rsnap);
        bool active = have_reg && rsnap.regulating;
        menu_control_mode_t current_mode = menu_get_mode();
        float target_display = have_reg ? rsnap.target_c : NAN;
        int remaining_minutes = have_reg ? (int)(rsnap.remaining_sec / 60) : 0;
        float measured_display = have_reg ? rsnap.measured_c : NAN;
        int pwm_display = have_reg ? (int)rsnap.pwm_duty : 0;

        if (!active && current_mode == MENU_CONTROL_MANUAL)
        {
            target_display = (float)menu_get_setpoint();
            remaining_minutes = menu_get_point_time();
        }

        menu_set_status(
            active, current_mode, measured_display, target_display, pwm_display, remaining_minutes);

        char wifi_mode[16];
        char wifi_ssid[33];
        char wifi_ip[16];
        char wifi_ap_password[64];
        char wifi_connection_status[16];
        wifi_get_display_details(wifi_mode,
                                 sizeof(wifi_mode),
                                 wifi_ssid,
                                 sizeof(wifi_ssid),
                                 wifi_ip,
                                 sizeof(wifi_ip),
                                 wifi_ap_password,
                                 sizeof(wifi_ap_password));
        wifi_get_connection_status(wifi_connection_status, sizeof(wifi_connection_status));
        menu_set_wifi_details(
            wifi_mode, wifi_ssid, wifi_ip, wifi_ap_password, wifi_connection_status);

        menu_get_display_lines(line1, line2, line3, line4);
        oled_display_menu(line1, line2, line3, line4);

        app_wdg_feed(APP_WDG_TASK_DISPLAY);
        uint32_t delay_ms =
            (menu_is_in_menu_mode() || menu_is_editing() || wifi_is_connecting()) ? 100 : 1000;
        vTaskDelay(pdMS_TO_TICKS(delay_ms));

        STACK_MONITOR_CHECK("display_task", &stack_mon, STACK_CHECK_INTERVAL_DISPLAY);
    }
}
#endif /* CONFIG_OLED_ENABLE */

/* Boot-time sanity: no two configured peripherals may share a GPIO.
 * Kconfig cannot cross-check this; catching it here turns a silent
 * miswire into a loud log line. Non-fatal by design. */
#ifndef CONFIG_OLED_I2C_SDA_GPIO
    #define CONFIG_OLED_I2C_SDA_GPIO 6
#endif
#ifndef CONFIG_OLED_I2C_SCL_GPIO
    #define CONFIG_OLED_I2C_SCL_GPIO 7
#endif
#ifndef CONFIG_MAX6675_PIN_MISO
    #define CONFIG_MAX6675_PIN_MISO 19
#endif
#ifndef CONFIG_MAX6675_PIN_CS
    #define CONFIG_MAX6675_PIN_CS 5
#endif
#ifndef CONFIG_MAX6675_PIN_SCK
    #define CONFIG_MAX6675_PIN_SCK 18
#endif
#ifndef CONFIG_MAX6675_PIN_MOSI
    #define CONFIG_MAX6675_PIN_MOSI 20
#endif
#ifndef CONFIG_EC11_PIN_TRA
    #define CONFIG_EC11_PIN_TRA 2
#endif
#ifndef CONFIG_EC11_PIN_TRB
    #define CONFIG_EC11_PIN_TRB 3
#endif
#ifndef CONFIG_EC11_PIN_PSH
    #define CONFIG_EC11_PIN_PSH 1
#endif
#ifndef CONFIG_STATUS_LED_GPIO
    #define CONFIG_STATUS_LED_GPIO 8
#endif
#ifndef CONFIG_PWM_LED_GPIO
    #define CONFIG_PWM_LED_GPIO 10
#endif

static bool gpio_config_has_conflicts(void)
{
    typedef struct
    {
        int gpio;
        const char *name;
    } pin_assignment_t;
    const pin_assignment_t pins[] = {
        {RELAY_GPIO_PIN, "relay"},
#ifdef CONFIG_LED_ENABLE
        {CONFIG_STATUS_LED_GPIO, "status LED"},
        {CONFIG_PWM_LED_GPIO, "PWM LED"},
#endif
#ifdef CONFIG_OLED_ENABLE
        {CONFIG_OLED_I2C_SDA_GPIO, "OLED SDA"},
        {CONFIG_OLED_I2C_SCL_GPIO, "OLED SCL"},
#endif
        {CONFIG_MAX6675_PIN_MISO, "MAX6675 MISO"},
        {CONFIG_MAX6675_PIN_CS, "MAX6675 CS"},
        {CONFIG_MAX6675_PIN_SCK, "MAX6675 SCK"},
        {CONFIG_MAX6675_PIN_MOSI, "MAX6675 MOSI"},
        {CONFIG_EC11_PIN_TRA, "EC11 TRA"},
        {CONFIG_EC11_PIN_TRB, "EC11 TRB"},
        {CONFIG_EC11_PIN_PSH, "EC11 PSH"},
    };
    bool conflict = false;
    const size_t count = sizeof(pins) / sizeof(pins[0]);
    for (size_t i = 0; i < count; i++)
    {
        for (size_t j = i + 1; j < count; j++)
        {
            if (pins[i].gpio == pins[j].gpio)
            {
                ESP_LOGE(TAG,
                         "GPIO conflict: %s and %s both on GPIO %d",
                         pins[i].name,
                         pins[j].name,
                         pins[i].gpio);
                conflict = true;
            }
        }
    }
    return conflict;
}

void app_main(void)
{
    if (gpio_config_has_conflicts())
    {
        ESP_LOGE(TAG, "GPIO pin conflict in menuconfig - affected peripheral may misbehave");
    }

    // 1) Safety outputs first: relay OFF before anything that takes time.
    esp_err_t ret = relay_control_init();
    bool relay_ok = (ret == ESP_OK);
    if (!relay_ok)
    {
        ESP_LOGE(TAG,
                 "Relay control initialization failed: %s - regulation task will NOT start",
                 esp_err_to_name(ret));
    }
    else
    {
        ESP_LOGI(TAG, "Relay control initialized on GPIO %d (OFF)", RELAY_GPIO_PIN);
    }

    // 2) Temperature sensor + background measurement task.
    ret = temp_sensor_init();
    if (ret != ESP_OK)
    {
        ESP_LOGW(TAG,
                 "%s sensor not found (check hardware) - measurement task will keep retrying",
                 TEMP_SENSOR_TYPE);
    }
    else
    {
        ESP_LOGI(TAG, "%s temperature sensor initialized successfully", TEMP_SENSOR_TYPE);
    }
    if (!init_temp_measurement())
    {
        ESP_LOGW(TAG, "Temperature measurement task not started - regulation will refuse to start");
    }

    // 3) Regulation core: config_store loads NVS (once) + PID/PWM defaults.
    init_points();

    // 4) Wi-Fi.
    wifi_init();

#ifdef CONFIG_LED_ENABLE
    ret = led_control_init();
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "LED control initialization failed: %s (non-critical)", esp_err_to_name(ret));
    }
    else
    {
        led_rgb_set_color(0, 255, 0);
    }
#endif

#ifdef CONFIG_OLED_ENABLE
    ret = oled_display_init();
    if (ret != ESP_OK)
    {
        ESP_LOGE(
            TAG, "OLED display initialization failed: %s (non-critical)", esp_err_to_name(ret));
    }
    else
    {
        ESP_LOGI(TAG, "OLED display initialized successfully");
    }
#endif

    // 5) Telemetry ring buffer (non-fatal on failure).
    if (pid_log_init() != ESP_OK)
    {
        ESP_LOGW(TAG, "PID logging buffer init failed");
    }

#if defined(CONFIG_OLED_ENABLE) && defined(CONFIG_EC11_ENABLE)
    ret = menu_init();
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Menu system initialization failed: %s (non-critical)", esp_err_to_name(ret));
    }
    else
    {
        ESP_LOGI(TAG,
                 "Menu system initialized (encoder on GPIO %d/%d, button on GPIO %d)",
                 CONFIG_EC11_PIN_TRA,
                 CONFIG_EC11_PIN_TRB,
                 CONFIG_EC11_PIN_PSH);
    }
#endif

    // 6) HTTP server.
    if (start_webserver() == NULL)
    {
        ESP_LOGE(TAG,
                 "HTTP server failed to start - web UI unavailable (menu/regulation still work)");
    }

    ret = app_wdg_init();
    if (ret != ESP_OK)
    {
        ESP_LOGW(TAG, "Application watchdog init failed: %s", esp_err_to_name(ret));
    }

    // 7) Tasks - verify creation: a silently missing reg_task means no control loop.
    if (relay_ok)
    {
        if (xTaskCreate(regulation_task, "reg_task", 4096, NULL, 5, NULL) != pdPASS)
        {
            ESP_LOGE(TAG, "Failed to create regulation task!");
        }
    }

#ifdef CONFIG_LED_ENABLE
    if (xTaskCreate(led_update_task, "led_task", 4096, NULL, 4, NULL) != pdPASS)
    {
        ESP_LOGE(TAG, "Failed to create LED task (non-critical)");
    }
#endif

#ifdef CONFIG_OLED_ENABLE
    if (xTaskCreate(display_update_task, "display_task", 4096, NULL, 2, NULL) != pdPASS)
    {
        ESP_LOGE(TAG, "Failed to create display task (non-critical)");
    }
#endif

    ESP_LOGI(TAG, "Startup complete. Connect to WiFi network and open browser.");
}
