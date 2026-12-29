/**
 * @file EC11_EncoderDriver.c
 * @brief EC11 Rotary Encoder Driver - PCNT Hardware Implementation
 * 
 * Uses ESP32-C6 PCNT (Pulse Counter) peripheral for hardware quadrature decoding.
 * Button (PSH) uses GPIO ISR.
 * 
 * Features:
 * - Zero CPU overhead for encoder rotation (hardware decoding)
 * - Hardware glitch filtering
 * - 32-bit position tracking (16-bit PCNT + overflow counter)
 * - Debounced button handling
 */

#include "EC11_EncoderDriver.h"
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "sdkconfig.h"

static const char *TAG = "EC11";

/* Button debounce timing (microseconds) */
#ifdef CONFIG_EC11_DEBOUNCE_BUTTON_MS
    #define BUTTON_DEBOUNCE_US (CONFIG_EC11_DEBOUNCE_BUTTON_MS * 1000)
#else
    #define BUTTON_DEBOUNCE_US 50000 // Default: 50ms for button press
#endif

/* Glitch filter for encoder (nanoseconds) 
 * ESP32-C6 PCNT max glitch filter: ~100,000 ns (100 µs)
 * Convert Kconfig milliseconds to microseconds (1ms = 1000µs), then clamp to hardware limit
 */
#ifdef CONFIG_EC11_DEBOUNCE_ENCODER_MS
    #define ENCODER_GLITCH_FILTER_NS (CONFIG_EC11_DEBOUNCE_ENCODER_MS * 1000) // ms → µs
#else
    #define ENCODER_GLITCH_FILTER_NS 1000 // Default: 1µs
#endif

/* PCNT hardware limit for glitch filter (nanoseconds) */
#define PCNT_MAX_GLITCH_NS 100000 // 100 µs max on ESP32-C6

/* PCNT counter limits for overflow tracking.
 *
 * With accum_count = 0 the hardware counter wraps between PCNT_LOW_LIMIT
 * and PCNT_HIGH_LIMIT, so one full wrap cycle spans
 * (PCNT_HIGH_LIMIT - PCNT_LOW_LIMIT + 1) distinct counts (65535 here),
 * not PCNT_HIGH_LIMIT alone. Overflow reconstruction therefore
 * multiplies the overflow count by PCNT_COUNT_SPAN.
 *
 * VERIFY ON HARDWARE: multiplier derived from wrap span; confirm
 * position continuity across wrap on bench. */
#define PCNT_HIGH_LIMIT 32767
#define PCNT_LOW_LIMIT  -32767
#define PCNT_COUNT_SPAN (PCNT_HIGH_LIMIT - PCNT_LOW_LIMIT + 1)

/* Driver state */
static struct
{
    gpio_num_t pin_tra;
    gpio_num_t pin_trb;
    gpio_num_t pin_psh;
    pcnt_unit_handle_t pcnt_unit;         // PCNT unit handle
    pcnt_channel_handle_t pcnt_chan;      // PCNT channel handle
    volatile int32_t pcnt_overflow_count; // Track PCNT overflows for full 32-bit range
    int32_t position_offset;              // Software offset set by ec11_set_position()
    volatile bool button_pressed;         // volatile: modified in ISR, read in main thread
    bool initialized;
    int64_t last_button_time_us; // Last button state change time
    uint32_t button_debounce_us; // Runtime configurable button debounce
} ec11_driver = {.pin_tra = GPIO_NUM_NC,
                 .pin_trb = GPIO_NUM_NC,
                 .pin_psh = GPIO_NUM_NC,
                 .pcnt_unit = NULL,
                 .pcnt_chan = NULL,
                 .pcnt_overflow_count = 0,
                 .position_offset = 0,
                 .button_pressed = false,
                 .initialized = false,
                 .last_button_time_us = 0,
                 .button_debounce_us = BUTTON_DEBOUNCE_US};

/**
 * @brief PCNT watch event callback - handles counter limits (overflow/underflow)
 */
static bool IRAM_ATTR ec11_pcnt_watch_cb(pcnt_unit_handle_t unit,
                                         const pcnt_watch_event_data_t *edata,
                                         void *user_ctx)
{
    (void)unit;
    (void)user_ctx;

    /* Poll-only driver (see EC11_EncoderDriver.h): this watch callback
     * exists solely to track counter wraps for ec11_get_position();
     * it no longer dispatches user callbacks. */
    if (edata->watch_point_value == PCNT_HIGH_LIMIT) // High limit reached
    {
        ec11_driver.pcnt_overflow_count++;
    }
    else if (edata->watch_point_value == PCNT_LOW_LIMIT) // Low limit reached
    {
        ec11_driver.pcnt_overflow_count--;
    }

    return false; // No task yield needed
}

/**
 * @brief GPIO interrupt handler for button (PSH)
 */
static void IRAM_ATTR ec11_button_isr_handler(void *arg)
{
    int64_t now_us = esp_timer_get_time();

    // Debounce: ignore transitions too close together
    if ((now_us - ec11_driver.last_button_time_us) < ec11_driver.button_debounce_us)
    {
        return;
    }

    // Read button state (active LOW for EC11)
    bool pressed = (gpio_get_level(ec11_driver.pin_psh) == 0);

    if (pressed != ec11_driver.button_pressed)
    {
        /* Poll-only driver: just record the debounced state for
         * ec11_get_button_state(); no user callback is dispatched. */
        ec11_driver.button_pressed = pressed;
        ec11_driver.last_button_time_us = now_us;
    }
}

esp_err_t ec11_init(const ec11_config_t *config)
{
    if (config == NULL)
    {
        ESP_LOGE(TAG, "Invalid config pointer");
        return ESP_ERR_INVALID_ARG;
    }

    // Validate GPIO pins
    if (config->pin_tra == GPIO_NUM_NC || config->pin_trb == GPIO_NUM_NC ||
        config->pin_psh == GPIO_NUM_NC)
    {
        ESP_LOGE(TAG, "Invalid pins: all pins must be valid (not GPIO_NUM_NC)");
        return ESP_ERR_INVALID_ARG;
    }

    if (config->pin_tra == config->pin_trb || config->pin_tra == config->pin_psh ||
        config->pin_trb == config->pin_psh)
    {
        ESP_LOGE(TAG,
                 "Invalid pins: TRA, TRB, and PSH must be different (TRA=%d, TRB=%d, PSH=%d)",
                 config->pin_tra,
                 config->pin_trb,
                 config->pin_psh);
        return ESP_ERR_INVALID_ARG;
    }

    if (config->pin_tra >= GPIO_NUM_MAX || config->pin_trb >= GPIO_NUM_MAX ||
        config->pin_psh >= GPIO_NUM_MAX)
    {
        ESP_LOGE(TAG, "Invalid pins: GPIO numbers must be < %d", GPIO_NUM_MAX);
        return ESP_ERR_INVALID_ARG;
    }

    if (ec11_driver.initialized)
    {
        ESP_LOGW(TAG, "Encoder already initialized, deinitializing first");
        ec11_deinit();
    }

    ESP_LOGI(TAG,
             "Initializing EC11 encoder (PCNT hardware mode): TRA=GPIO%d, TRB=GPIO%d, PSH=GPIO%d",
             config->pin_tra,
             config->pin_trb,
             config->pin_psh);

    // Store configuration
    ec11_driver.pin_tra = config->pin_tra;
    ec11_driver.pin_trb = config->pin_trb;
    ec11_driver.pin_psh = config->pin_psh;
    ec11_driver.pcnt_overflow_count = 0;
    ec11_driver.position_offset = 0;
    ec11_driver.button_pressed = false;

    // Determine glitch filter duration (clamp to PCNT hardware limit)
    uint32_t glitch_filter_ns = (config->debounce_encoder_us > 0)
                                    ? (config->debounce_encoder_us * 1000)
                                    : ENCODER_GLITCH_FILTER_NS;

    // Clamp to hardware maximum
    if (glitch_filter_ns > PCNT_MAX_GLITCH_NS)
    {
        ESP_LOGW(TAG,
                 "Glitch filter %lu ns exceeds hardware limit, clamping to %d ns",
                 glitch_filter_ns,
                 PCNT_MAX_GLITCH_NS);
        glitch_filter_ns = PCNT_MAX_GLITCH_NS;
    }

    // Button debounce
    ec11_driver.button_debounce_us =
        (config->debounce_button_us > 0) ? config->debounce_button_us : BUTTON_DEBOUNCE_US;

    ESP_LOGI(TAG,
             "PCNT glitch filter: %lu ns, button debounce: %lu us",
             glitch_filter_ns,
             ec11_driver.button_debounce_us);

    esp_err_t ret = ESP_OK;

    /* ========== PCNT Hardware Quadrature Decoding ========== */

    // Configure TRA and TRB as GPIO inputs with pull-ups BEFORE giving them to PCNT
    // This ensures pull-ups are active when PCNT takes over the pins
    if (config->pull_up_enable)
    {
        gpio_config_t io_conf_encoder = {.pin_bit_mask =
                                             (1ULL << config->pin_tra) | (1ULL << config->pin_trb),
                                         .mode = GPIO_MODE_INPUT,
                                         .pull_up_en = GPIO_PULLUP_ENABLE,
                                         .pull_down_en = GPIO_PULLDOWN_DISABLE,
                                         .intr_type = GPIO_INTR_DISABLE};
        ret = gpio_config(&io_conf_encoder);
        if (ret != ESP_OK)
        {
            ESP_LOGE(TAG, "Failed to configure TRA/TRB GPIO: %s", esp_err_to_name(ret));
            return ret;
        }
        ESP_LOGI(TAG, "TRA/TRB pull-ups enabled");
    }

    // Read initial pin states for diagnostics
    int tra_level = gpio_get_level(config->pin_tra);
    int trb_level = gpio_get_level(config->pin_trb);
    ESP_LOGI(TAG,
             "Initial pin levels: TRA(GPIO%d)=%d, TRB(GPIO%d)=%d",
             config->pin_tra,
             tra_level,
             config->pin_trb,
             trb_level);

    // Create PCNT unit
    pcnt_unit_config_t unit_config = {
        .high_limit = PCNT_HIGH_LIMIT, // +32767
        .low_limit = PCNT_LOW_LIMIT,   // -32767
        .flags.accum_count = 0,        // Don't accumulate across restarts
    };
    ret = pcnt_new_unit(&unit_config, &ec11_driver.pcnt_unit);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to create PCNT unit: %s", esp_err_to_name(ret));
        return ret;
    }

    // Configure glitch filter (hardware debouncing)
    pcnt_glitch_filter_config_t filter_config = {
        .max_glitch_ns = glitch_filter_ns,
    };
    ret = pcnt_unit_set_glitch_filter(ec11_driver.pcnt_unit, &filter_config);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to set glitch filter: %s", esp_err_to_name(ret));
        pcnt_del_unit(ec11_driver.pcnt_unit);
        return ret;
    }

    // Create PCNT channel for quadrature decoding
    pcnt_chan_config_t chan_config = {
        .edge_gpio_num = config->pin_tra,  // Signal that determines count edge
        .level_gpio_num = config->pin_trb, // Signal that determines count direction
    };
    ret = pcnt_new_channel(ec11_driver.pcnt_unit, &chan_config, &ec11_driver.pcnt_chan);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to create PCNT channel: %s", esp_err_to_name(ret));
        pcnt_del_unit(ec11_driver.pcnt_unit);
        return ret;
    }

    // Configure quadrature decoding actions
    // When TRA rises: if TRB=0 increment (CW), if TRB=1 decrement (CCW)
    // When TRA falls: if TRB=0 decrement (CCW), if TRB=1 increment (CW)
    ret = pcnt_channel_set_edge_action(ec11_driver.pcnt_chan,
                                       PCNT_CHANNEL_EDGE_ACTION_INCREASE,  // TRA rising edge
                                       PCNT_CHANNEL_EDGE_ACTION_DECREASE); // TRA falling edge
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to set edge action: %s", esp_err_to_name(ret));
        pcnt_del_channel(ec11_driver.pcnt_chan);
        pcnt_del_unit(ec11_driver.pcnt_unit);
        return ret;
    }

    ret = pcnt_channel_set_level_action(
        ec11_driver.pcnt_chan,
        PCNT_CHANNEL_LEVEL_ACTION_KEEP,     // TRB low: keep edge direction
        PCNT_CHANNEL_LEVEL_ACTION_INVERSE); // TRB high: invert edge direction
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to set level action: %s", esp_err_to_name(ret));
        pcnt_del_channel(ec11_driver.pcnt_chan);
        pcnt_del_unit(ec11_driver.pcnt_unit);
        return ret;
    }

    // Add watch points for overflow/underflow detection
    ret = pcnt_unit_add_watch_point(ec11_driver.pcnt_unit, PCNT_HIGH_LIMIT);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to add high watch point: %s", esp_err_to_name(ret));
        pcnt_del_channel(ec11_driver.pcnt_chan);
        pcnt_del_unit(ec11_driver.pcnt_unit);
        return ret;
    }

    ret = pcnt_unit_add_watch_point(ec11_driver.pcnt_unit, PCNT_LOW_LIMIT);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to add low watch point: %s", esp_err_to_name(ret));
        pcnt_del_channel(ec11_driver.pcnt_chan);
        pcnt_del_unit(ec11_driver.pcnt_unit);
        return ret;
    }

    // Register watch event callback
    pcnt_event_callbacks_t cbs = {
        .on_reach = ec11_pcnt_watch_cb,
    };
    ret = pcnt_unit_register_event_callbacks(ec11_driver.pcnt_unit, &cbs, NULL);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to register watch callback: %s", esp_err_to_name(ret));
        pcnt_del_channel(ec11_driver.pcnt_chan);
        pcnt_del_unit(ec11_driver.pcnt_unit);
        return ret;
    }

    // Enable PCNT unit
    ret = pcnt_unit_enable(ec11_driver.pcnt_unit);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to enable PCNT unit: %s", esp_err_to_name(ret));
        pcnt_del_channel(ec11_driver.pcnt_chan);
        pcnt_del_unit(ec11_driver.pcnt_unit);
        return ret;
    }

    // Start counting
    ret = pcnt_unit_clear_count(ec11_driver.pcnt_unit);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to clear PCNT count: %s", esp_err_to_name(ret));
        pcnt_unit_disable(ec11_driver.pcnt_unit);
        pcnt_del_channel(ec11_driver.pcnt_chan);
        pcnt_del_unit(ec11_driver.pcnt_unit);
        return ret;
    }

    ret = pcnt_unit_start(ec11_driver.pcnt_unit);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to start PCNT unit: %s", esp_err_to_name(ret));
        pcnt_unit_disable(ec11_driver.pcnt_unit);
        pcnt_del_channel(ec11_driver.pcnt_chan);
        pcnt_del_unit(ec11_driver.pcnt_unit);
        return ret;
    }

    ESP_LOGI(TAG, "✅ PCNT unit initialized (hardware quadrature decoding active)");

    /* ========== Button Configuration (GPIO ISR) ========== */

    // Configure PSH pin (button, active LOW)
    gpio_config_t io_conf_psh = {.pin_bit_mask = (1ULL << config->pin_psh),
                                 .mode = GPIO_MODE_INPUT,
                                 .pull_up_en = config->pull_up_enable ? GPIO_PULLUP_ENABLE
                                                                      : GPIO_PULLUP_DISABLE,
                                 .pull_down_en = GPIO_PULLDOWN_DISABLE,
                                 .intr_type = GPIO_INTR_ANYEDGE};
    ret = gpio_config(&io_conf_psh);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to configure PSH pin: %s", esp_err_to_name(ret));
        pcnt_unit_stop(ec11_driver.pcnt_unit);
        pcnt_unit_disable(ec11_driver.pcnt_unit);
        pcnt_del_channel(ec11_driver.pcnt_chan);
        pcnt_del_unit(ec11_driver.pcnt_unit);
        return ret;
    }

    // Install GPIO ISR service for button
    ret = gpio_install_isr_service(0);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) // Already installed is OK
    {
        ESP_LOGE(TAG, "Failed to install ISR service: %s", esp_err_to_name(ret));
        pcnt_unit_stop(ec11_driver.pcnt_unit);
        pcnt_unit_disable(ec11_driver.pcnt_unit);
        pcnt_del_channel(ec11_driver.pcnt_chan);
        pcnt_del_unit(ec11_driver.pcnt_unit);
        return ret;
    }

    // Add ISR handler for button pin
    ret = gpio_isr_handler_add(config->pin_psh, ec11_button_isr_handler, NULL);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to add PSH ISR handler: %s", esp_err_to_name(ret));
        pcnt_unit_stop(ec11_driver.pcnt_unit);
        pcnt_unit_disable(ec11_driver.pcnt_unit);
        pcnt_del_channel(ec11_driver.pcnt_chan);
        pcnt_del_unit(ec11_driver.pcnt_unit);
        return ret;
    }

    // Read initial button state
    ec11_driver.button_pressed = (gpio_get_level(config->pin_psh) == 0);

    ec11_driver.initialized = true;
    ESP_LOGI(TAG,
             "✅ EC11 encoder fully initialized (button: %s)",
             ec11_driver.button_pressed ? "PRESSED" : "RELEASED");

    return ESP_OK;
}

int32_t ec11_get_position(void)
{
    if (!ec11_driver.initialized)
    {
        return 0;
    }

    // Get current PCNT count
    int pcnt_count = 0;
    pcnt_unit_get_count(ec11_driver.pcnt_unit, &pcnt_count);

    // Combine hardware count with overflow tracking for full 32-bit range,
    // plus the software offset set via ec11_set_position().
    // Each wrap is PCNT_COUNT_SPAN counts (high - low + 1 for
    // accum_count = 0; see the VERIFY ON HARDWARE note at PCNT_HIGH_LIMIT).
    return (ec11_driver.pcnt_overflow_count * PCNT_COUNT_SPAN) + pcnt_count +
           ec11_driver.position_offset;
}

esp_err_t ec11_reset_position(void)
{
    if (!ec11_driver.initialized)
    {
        return ESP_ERR_INVALID_STATE;
    }

    pcnt_unit_clear_count(ec11_driver.pcnt_unit);
    ec11_driver.pcnt_overflow_count = 0;
    ec11_driver.position_offset = 0;
    ESP_LOGD(TAG, "Position reset to 0");
    return ESP_OK;
}

esp_err_t ec11_set_position(int32_t position)
{
    if (!ec11_driver.initialized)
    {
        return ESP_ERR_INVALID_STATE;
    }

    // ESP-IDF PCNT has no direct set_count(): clear the hardware counter and
    // remember the requested position as a software offset that
    // ec11_get_position() adds to the overflow-reconstructed hardware count.
    pcnt_unit_clear_count(ec11_driver.pcnt_unit);
    ec11_driver.pcnt_overflow_count = 0;
    ec11_driver.position_offset = position;
    ESP_LOGD(TAG, "Position set to %ld", (long)position);
    return ESP_OK;
}

bool ec11_get_button_state(void)
{
    return ec11_driver.button_pressed;
}

bool ec11_is_initialized(void)
{
    return ec11_driver.initialized;
}

esp_err_t ec11_deinit(void)
{
    if (!ec11_driver.initialized)
    {
        return ESP_OK; // Already deinitialized
    }

    ESP_LOGI(TAG, "Deinitializing EC11 encoder");

    // Stop and cleanup PCNT resources
    pcnt_unit_stop(ec11_driver.pcnt_unit);
    pcnt_unit_disable(ec11_driver.pcnt_unit);
    pcnt_del_channel(ec11_driver.pcnt_chan);
    pcnt_del_unit(ec11_driver.pcnt_unit);
    ec11_driver.pcnt_unit = NULL;
    ec11_driver.pcnt_chan = NULL;
    ec11_driver.pcnt_overflow_count = 0;
    ec11_driver.position_offset = 0;

    // Remove button ISR handler
    gpio_isr_handler_remove(ec11_driver.pin_psh);

    // Reset driver state
    ec11_driver.pin_tra = GPIO_NUM_NC;
    ec11_driver.pin_trb = GPIO_NUM_NC;
    ec11_driver.pin_psh = GPIO_NUM_NC;
    ec11_driver.button_pressed = false;
    ec11_driver.initialized = false;

    ESP_LOGI(TAG, "✅ EC11 encoder deinitialized");
    return ESP_OK;
}
