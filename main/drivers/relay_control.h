/**
 * @file relay_control.h
 * @brief Relay GPIO output driver (pin and polarity configured via Kconfig).
 */

#ifndef RELAY_CONTROL_H
#define RELAY_CONTROL_H

#include <stdbool.h>
#include "esp_err.h"
#include "sdkconfig.h"

#ifndef CONFIG_RELAY_GPIO_PIN
    #define CONFIG_RELAY_GPIO_PIN 11
#endif
#define RELAY_GPIO_PIN CONFIG_RELAY_GPIO_PIN

/** @brief Configure relay GPIO as output and drive it OFF. */
esp_err_t relay_control_init(void);

/** @brief Drive relay ON (true) or OFF (false), respecting configured polarity. */
void relay_set_state(bool state);

/** @return true if the relay is currently ON. */
bool relay_get_state(void);

#endif /* RELAY_CONTROL_H */
