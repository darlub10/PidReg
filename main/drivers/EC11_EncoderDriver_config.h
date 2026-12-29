/**
 * @file EC11_EncoderDriver_config.h
 * @brief EC11 Encoder Kconfig Helper Functions
 *
 * Provides convenience functions to initialize encoder from Kconfig settings
 */

#ifndef EC11_ENCODER_DRIVER_CONFIG_H
#define EC11_ENCODER_DRIVER_CONFIG_H

#include "EC11_EncoderDriver.h"
#include "sdkconfig.h"

#ifdef __cplusplus
extern "C"
{
#endif

    /**
 * @brief Initialize EC11 encoder using Kconfig settings
 *
 * This is a convenience function that reads configuration from menuconfig
 * and initializes the encoder accordingly.
 *
 * To use:
 * 1. Run `idf.py menuconfig`
 * 2. Navigate to "EC11 Rotary Encoder Configuration"
 * 3. Enable encoder and configure GPIO pins
 * 4. Call this function to initialize with those settings
 *
 * @return
 *     - ESP_OK: Success
 *     - ESP_ERR_NOT_SUPPORTED: Encoder disabled in Kconfig
 *     - Other error codes from ec11_init()
 *
 * @example
 * void app_main(void) {
 *     esp_err_t ret = ec11_init_from_config();
 *     if (ret == ESP_OK) {
 *         // Poll ec11_get_position() / ec11_get_button_state().
 *     }
 * }
 *
 * Kept (not removed as dead code) because app_menu.c menu_init() calls
 * ec11_init_from_config() directly; the former ec11_is_enabled_in_config()
 * and ec11_get_config_pins() helpers here had no callers and were removed.
 */
    static inline esp_err_t ec11_init_from_config(void)
    {
#ifdef CONFIG_EC11_ENABLE
        ec11_config_t config = {
            .pin_tra = (gpio_num_t)CONFIG_EC11_PIN_TRA,
            .pin_trb = (gpio_num_t)CONFIG_EC11_PIN_TRB,
            .pin_psh = (gpio_num_t)CONFIG_EC11_PIN_PSH,
            .pull_up_enable = CONFIG_EC11_PULL_UP,
            .debounce_encoder_us = 0, // 0 = use Kconfig default
            .debounce_button_us = 0   // 0 = use Kconfig default
        };

        return ec11_init(&config);
#else
    return ESP_ERR_NOT_SUPPORTED; // Encoder disabled in Kconfig
#endif
    }

#ifdef __cplusplus
}
#endif

#endif // EC11_ENCODER_DRIVER_CONFIG_H
