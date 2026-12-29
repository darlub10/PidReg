/**
 * @file led_control.h
 * @brief WS2812 RGB status LED and optional PWM output indicator LED.
 */

#ifndef LED_CONTROL_H
#define LED_CONTROL_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

/** @brief Initialize RGB and PWM LEDs. Must be called before other functions. */
esp_err_t led_control_init(void);

/** @brief Set RGB LED color (0..255 per channel). */
void led_rgb_set_color(uint8_t red, uint8_t green, uint8_t blue);

/** @brief Set PWM LED duty cycle (0..100%). */
void led_pwm_set_duty(uint8_t duty_percent);

/**
 * @brief Update indicator LEDs from PID output.
 * @param output PID duty cycle [0..100%] (drives the PWM LED).
 * @param pwm_active Gates the WS2812 red intensity during the active PWM window.
 */
void led_pwm_update_from_pid(uint8_t output, bool pwm_active);

/** @brief Turn off the PWM LED. */
void led_pwm_off(void);

#endif /* LED_CONTROL_H */
