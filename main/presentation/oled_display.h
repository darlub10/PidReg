/**
 * @file oled_display.h
 * @brief Application-level OLED display wrapper (uses hal_display / SH1106).
 */

#ifndef OLED_DISPLAY_H
#define OLED_DISPLAY_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

/** @brief Initialize the OLED display via the display HAL. */
esp_err_t oled_display_init(void);

/** @brief Clear the OLED display. */
void oled_display_clear(void);

/** @brief Draw text on line 0..7. */
void oled_display_text(const char *text, uint8_t line);

/** @brief Render 4 menu lines (up to 21 chars each) to the OLED. */
void oled_display_menu(const char *line1, const char *line2, const char *line3, const char *line4);

#endif /* OLED_DISPLAY_H */
