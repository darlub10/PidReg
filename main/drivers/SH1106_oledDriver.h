/**
 * @file SH1106_oledDriver.h
 * @brief SH1106 128x64 I2C OLED driver (single-task access; 21 chars/line).
 */

#ifndef SH1106_OLED_DRIVER_H
#define SH1106_OLED_DRIVER_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

/** @brief Initialize the SH1106 display controller. */
esp_err_t sh1106_init(void);

/** @brief Clear the internal framebuffer. */
void sh1106_clear(void);

/** @brief Draw text on line 0..7 (truncated to 21 chars). */
void sh1106_text(const char *text, uint8_t line);

/** @brief Transfer the framebuffer to the SH1106 over I2C. */
void sh1106_update(void);

#endif /* SH1106_OLED_DRIVER_H */
