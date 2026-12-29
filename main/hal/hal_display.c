/**
 * @file hal_display.c
 * @brief Display HAL Implementation - Dispatcher to Specific Drivers
 *
 * Routes calls to the OLED driver.
 *
 * Kept as driver seam: single implementation today (SH1106), swap point
 * if a second display is added; policy decided Dec 2026 - keep both thin
 * HALs (this one and hal_temp_sensor.h) for symmetry.
 */

#include "hal_display.h"

// Display controller is fixed to SH1106.
#include "SH1106_oledDriver.h"
#define DISPLAY_DRIVER_NAME "SH1106"

esp_err_t display_init(void)
{
    return sh1106_init();
}

void display_clear(void)
{
    sh1106_clear();
}

void display_text(const char *text, uint8_t line)
{
    sh1106_text(text, line);
}

void display_update(void)
{
    sh1106_update();
}
