/**
 * @file EC11_EncoderDriver.h
 * @brief EC11 quadrature rotary encoder and push-button driver (poll-only API).
 */

#ifndef EC11_ENCODER_DRIVER_H
#define EC11_ENCODER_DRIVER_H

#include <stdbool.h>
#include <stdint.h>
#include "driver/gpio.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C"
{
#endif

    /** @brief Encoder rotation direction. */
    typedef enum
    {
        EC11_DIR_CW = 1,
        EC11_DIR_CCW = -1,
        EC11_DIR_NONE = 0
    } ec11_direction_t;

    /** @brief Encoder pin and debounce configuration. */
    typedef struct
    {
        gpio_num_t pin_tra;           /**< Quadrature A GPIO */
        gpio_num_t pin_trb;           /**< Quadrature B GPIO */
        gpio_num_t pin_psh;           /**< Push-button GPIO */
        bool pull_up_enable;          /**< Enable internal pull-ups */
        uint16_t debounce_encoder_us; /**< Encoder debounce [us], 0 = Kconfig default */
        uint16_t debounce_button_us;  /**< Button debounce [us], 0 = Kconfig default */
    } ec11_config_t;

    /** @brief Configure GPIOs and initialize quadrature decoding. */
    esp_err_t ec11_init(const ec11_config_t *config);

    /** @return Accumulated detent position since init or last reset. */
    int32_t ec11_get_position(void);

    /** @brief Reset encoder position to zero. */
    esp_err_t ec11_reset_position(void);

    /** @brief Set encoder position to a specific value. */
    esp_err_t ec11_set_position(int32_t position);

    /** @return true if the push button is currently pressed. */
    bool ec11_get_button_state(void);

    /** @return true if the driver is initialized. */
    bool ec11_is_initialized(void);

    /** @brief Release encoder resources and disable interrupts. */
    esp_err_t ec11_deinit(void);

#ifdef __cplusplus
}
#endif

#endif /* EC11_ENCODER_DRIVER_H */
