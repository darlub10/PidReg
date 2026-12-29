/**
 * @file hal_display.h
 * @brief Thin HAL seam wrapping the SH1106 OLED display driver.
 */

#ifndef HAL_DISPLAY_H
#define HAL_DISPLAY_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

/** @brief Initialize I2C and the OLED display controller. */
esp_err_t display_init(void);

/** @brief Clear the display framebuffer. */
void display_clear(void);

/** @brief Draw a null-terminated string on line 0..7. */
void display_text(const char *text, uint8_t line);

/** @brief Flush the framebuffer to the display hardware. */
void display_update(void);

#endif /* HAL_DISPLAY_H */
