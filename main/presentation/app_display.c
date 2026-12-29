/**
 * @file app_display.c
 * @brief Application Display Layer Implementation
 * 
 * Provides application-level display functions using the display HAL.
 * Contains regulation-specific formatting and display logic.
 * The HAL layer provides hardware access (SH1106).
 */

#include <stdio.h>
#include <string.h>
#include "oled_display.h"
#include "hal_display.h"
#include "esp_log.h"

static const char *TAG = "OLED_APP";

// Previous menu state for change detection
static char s_prev_menu_line1[32] = {0};
static char s_prev_menu_line2[32] = {0};
static char s_prev_menu_line3[32] = {0};
static char s_prev_menu_line4[32] = {0};
static bool s_menu_initialized = false;

esp_err_t oled_display_init(void)
{
    ESP_LOGI(TAG, "Initializing OLED display (application layer)");

    // Initialize the HAL (which will initialize the selected driver)
    esp_err_t ret = display_init();
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Display HAL initialization failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ESP_LOGI(TAG, "OLED display initialized successfully");
    return ESP_OK;
}

void oled_display_clear(void)
{
    display_clear();
}

void oled_display_text(const char *text, uint8_t line)
{
    display_text(text, line);
}

void oled_display_menu(const char *line1, const char *line2, const char *line3, const char *line4)
{
    bool needs_update = false;

    // First call or mode transition: clear display and force update
    if (!s_menu_initialized)
    {
        display_clear();
        s_menu_initialized = true;
        needs_update = true;
        // Force all comparisons to pass
        s_prev_menu_line1[0] = '\0';
        s_prev_menu_line2[0] = '\0';
        s_prev_menu_line3[0] = '\0';
        s_prev_menu_line4[0] = '\0';
    }

    // Update line 1 if changed
    if (line1 && strcmp(line1, s_prev_menu_line1) != 0)
    {
        display_text(line1, 0);
        strncpy(s_prev_menu_line1, line1, sizeof(s_prev_menu_line1) - 1);
        s_prev_menu_line1[sizeof(s_prev_menu_line1) - 1] = '\0';
        needs_update = true;
    }

    // Update line 2 if changed
    if (line2 && strcmp(line2, s_prev_menu_line2) != 0)
    {
        display_text(line2, 2);
        strncpy(s_prev_menu_line2, line2, sizeof(s_prev_menu_line2) - 1);
        s_prev_menu_line2[sizeof(s_prev_menu_line2) - 1] = '\0';
        needs_update = true;
    }

    // Update line 3 if changed
    if (line3 && strcmp(line3, s_prev_menu_line3) != 0)
    {
        display_text(line3, 4);
        strncpy(s_prev_menu_line3, line3, sizeof(s_prev_menu_line3) - 1);
        s_prev_menu_line3[sizeof(s_prev_menu_line3) - 1] = '\0';
        needs_update = true;
    }

    // Update line 4 if changed
    if (line4 && strcmp(line4, s_prev_menu_line4) != 0)
    {
        display_text(line4, 6);
        strncpy(s_prev_menu_line4, line4, sizeof(s_prev_menu_line4) - 1);
        s_prev_menu_line4[sizeof(s_prev_menu_line4) - 1] = '\0';
        needs_update = true;
    }

    // Only refresh display if something changed
    if (needs_update)
    {
        display_update();
        ESP_LOGD(TAG,
                 "Menu updated: [%s] [%s] [%s] [%s]",
                 line1 ? line1 : "",
                 line2 ? line2 : "",
                 line3 ? line3 : "",
                 line4 ? line4 : "");
    }
}
