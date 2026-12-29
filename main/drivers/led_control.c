// led_control.c
#include <string.h>
#include "sdkconfig.h"
#include "led_control.h"
#include "esp_log.h"
#include "esp_err.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "led_strip.h"

// Set log level to ERROR only (disable verbose INFO/DEBUG logs)
static const char *TAG = "LED_CTRL";
#define LED_LOG_LEVEL ESP_LOG_ERROR
#ifdef LOG_LOCAL_LEVEL
    #undef LOG_LOCAL_LEVEL
#endif
#define LOG_LOCAL_LEVEL LED_LOG_LEVEL

// Board LED pins/brightness from Kconfig (defaults preserve the previous
// hardcoded values; #ifndef fallbacks follow the relay_control pattern).
#ifndef CONFIG_STATUS_LED_GPIO
    #define CONFIG_STATUS_LED_GPIO 8
#endif
#ifndef CONFIG_PWM_LED_GPIO
    #define CONFIG_PWM_LED_GPIO 10
#endif
#ifndef CONFIG_LED_BRIGHTNESS_PERCENT
    #define CONFIG_LED_BRIGHTNESS_PERCENT 16
#endif

// RGB LED Configuration (WS2812 addressable status LED)
#define RGB_LED_GPIO CONFIG_STATUS_LED_GPIO
/* Previous hardcoded value 16, now sourced from CONFIG_LED_BRIGHTNESS_PERCENT
 * (default 16, numerically identical). As before, this macro is not applied
 * to any pixel value, so visible behaviour is unchanged. */
#define RGB_LED_DEFAULT_BRIGHTNESS CONFIG_LED_BRIGHTNESS_PERCENT

// PWM LED Configuration (standard LED for PID output visualization)
#define PWM_LED_GPIO      CONFIG_PWM_LED_GPIO
#define PWM_LED_TIMER     LEDC_TIMER_0
#define PWM_LED_MODE      LEDC_LOW_SPEED_MODE
#define PWM_LED_CHANNEL   LEDC_CHANNEL_0
#define PWM_LED_DUTY_RES  LEDC_TIMER_13_BIT // 13-bit resolution (0-8191)
#define PWM_LED_FREQUENCY 5000              // 5 kHz

static led_strip_handle_t s_led_strip = NULL;
static bool s_pwm_initialized = false;

/* Dirty-check caches: last colour/duty actually written to the hardware.
 * led_update_task (main.c) calls the setters every ~100 ms even when the
 * state has not changed; skipping unchanged RMT/LEDC writes here keeps
 * that bus activity only for real changes. Seeded in init to the values
 * init itself applied (strip cleared to black, PWM duty 0). */
static uint8_t s_last_rgb_red = 0;
static uint8_t s_last_rgb_green = 0;
static uint8_t s_last_rgb_blue = 0;
static bool s_rgb_cache_valid = false;
static uint8_t s_last_pwm_duty_percent = 0;
static bool s_pwm_cache_valid = false;

/**
 * @brief Initialize RGB LED (WS2812)
 */
static esp_err_t led_rgb_init(void)
{
    led_strip_config_t strip_config = {
        .strip_gpio_num = RGB_LED_GPIO,
        .max_leds = 1, // Single LED on board
        .color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB,
        .led_model = LED_MODEL_WS2812,
        .flags.invert_out = false,
    };

    led_strip_rmt_config_t rmt_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10 * 1000 * 1000, // 10MHz
        .flags.with_dma = false,
    };

    esp_err_t ret = led_strip_new_rmt_device(&strip_config, &rmt_config, &s_led_strip);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to create RGB LED strip: %s", esp_err_to_name(ret));
        return ret;
    }

    // Clear LED on init
    led_strip_clear(s_led_strip);
    s_last_rgb_red = 0;
    s_last_rgb_green = 0;
    s_last_rgb_blue = 0;
    s_rgb_cache_valid = true;

    return ESP_OK;
}

/**
 * @brief Initialize PWM LED
 */
static esp_err_t led_pwm_init(void)
{
    // Prepare and configure timer
    ledc_timer_config_t ledc_timer = {.speed_mode = PWM_LED_MODE,
                                      .duty_resolution = PWM_LED_DUTY_RES,
                                      .timer_num = PWM_LED_TIMER,
                                      .freq_hz = PWM_LED_FREQUENCY,
                                      .clk_cfg = LEDC_AUTO_CLK};

    esp_err_t ret = ledc_timer_config(&ledc_timer);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to configure PWM timer: %s", esp_err_to_name(ret));
        return ret;
    }

    // Prepare and configure channel
    ledc_channel_config_t ledc_channel = {.speed_mode = PWM_LED_MODE,
                                          .channel = PWM_LED_CHANNEL,
                                          .timer_sel = PWM_LED_TIMER,
                                          .intr_type = LEDC_INTR_DISABLE,
                                          .gpio_num = PWM_LED_GPIO,
                                          .duty = 0, // Start with LED off
                                          .hpoint = 0};

    ret = ledc_channel_config(&ledc_channel);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to configure PWM channel: %s", esp_err_to_name(ret));
        return ret;
    }

    s_pwm_initialized = true;
    s_last_pwm_duty_percent = 0; // Channel configured above with duty 0
    s_pwm_cache_valid = true;
    return ESP_OK;
}

esp_err_t led_control_init(void)
{
    esp_err_t ret;

    // Initialize RGB LED
    ret = led_rgb_init();
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "RGB LED initialization failed");
        return ret;
    }

    // Initialize PWM LED
    ret = led_pwm_init();
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "PWM LED initialization failed");
        return ret;
    }

    return ESP_OK;
}

void led_rgb_set_color(uint8_t red, uint8_t green, uint8_t blue)
{
    if (s_led_strip == NULL)
    {
        ESP_LOGW(TAG, "RGB LED not initialized");
        return;
    }

    if (s_rgb_cache_valid && red == s_last_rgb_red && green == s_last_rgb_green &&
        blue == s_last_rgb_blue)
    {
        return; // Unchanged: skip the RMT refresh
    }

    led_strip_set_pixel(s_led_strip, 0, red, green, blue);
    led_strip_refresh(s_led_strip);
    s_last_rgb_red = red;
    s_last_rgb_green = green;
    s_last_rgb_blue = blue;
    s_rgb_cache_valid = true;
}

void led_pwm_set_duty(uint8_t duty_percent)
{
    if (!s_pwm_initialized)
    {
        ESP_LOGW(TAG, "PWM LED not initialized");
        return;
    }

    // Clamp duty to 0-100%
    if (duty_percent > 100)
    {
        duty_percent = 100;
    }

    if (s_pwm_cache_valid && duty_percent == s_last_pwm_duty_percent)
    {
        return; // Unchanged: skip the LEDC duty update
    }

    // Calculate duty value for 13-bit resolution (0-8191)
    uint32_t duty_value = (duty_percent * ((1 << PWM_LED_DUTY_RES) - 1)) / 100;

    // Set duty cycle
    ledc_set_duty(PWM_LED_MODE, PWM_LED_CHANNEL, duty_value);
    ledc_update_duty(PWM_LED_MODE, PWM_LED_CHANNEL);
    s_last_pwm_duty_percent = duty_percent;
    s_pwm_cache_valid = true;
}

void led_pwm_update_from_pid(uint8_t output, bool pwm_active)
{
    // Output is already uint8_t (0-100), no clamping needed.
    // The PWM LED always follows `output`; `pwm_active` below gates only
    // the WS2812 intensity (see led_control.h).
    led_pwm_set_duty(output);

    // Update WS2812 RGB LED red brightness based on PWM state
    // During PWM inactive state: brightness = 1 (barely visible)
    // During PWM active state: brightness = 255 (maximum)
    uint8_t red_intensity = pwm_active ? 255 : 1;

    led_rgb_set_color(red_intensity, 0, 0);
}

void led_pwm_off(void)
{
    led_pwm_set_duty(0);
}
