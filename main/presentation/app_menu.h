/**
 * @file app_menu.h
 * @brief EC11 rotary-encoder menu system for the OLED display.
 */

#ifndef APP_MENU_H
#define APP_MENU_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

/** @brief Minimum buffer size [bytes] for each line passed to menu_get_display_lines(). */
#define MENU_LINE_MAX 32

_Static_assert(MENU_LINE_MAX == 32, "MENU_LINE_MAX must be 32 bytes");

/** @brief Menu control mode. */
typedef enum
{
    MENU_CONTROL_MANUAL = 0,
    MENU_CONTROL_AUTO = 1
} menu_control_mode_t;

#ifdef __cplusplus
extern "C"
{
#endif

    /** @brief Initialize the EC11 encoder and menu state (does not create a task). */
    esp_err_t menu_init(void);

    /** @brief Poll encoder and button state (call at ~10-20 Hz). */
    void menu_poll(void);

    /** @brief Format the 4 OLED display lines (each buffer >= MENU_LINE_MAX bytes). */
    void menu_get_display_lines(char *line1, char *line2, char *line3, char *line4);

    /** @return true if currently navigating the menu (not the status screen). */
    bool menu_is_in_menu_mode(void);

    /** @return true if currently editing a parameter value. */
    bool menu_is_editing(void);

    /** @return Current control mode (MANUAL / AUTO). */
    menu_control_mode_t menu_get_mode(void);

    /** @return Current manual-mode setpoint [C]. */
    int menu_get_setpoint(void);

    /** @return Current manual-mode duration [min]. */
    int menu_get_point_time(void);

    /** @brief Update status-screen values (actual_temp may be NAN). */
    void menu_set_status(bool is_active,
                         menu_control_mode_t mode,
                         float actual_temp,
                         float target_temp,
                         int pwm_percent,
                         int time_to_end_min);

    /** @brief Update Wi-Fi mode, link status, IP address, and AP password. */
    void menu_set_wifi_details(const char *mode,
                               const char *ssid,
                               const char *ip,
                               const char *ap_password,
                               const char *connection_status);

    /** @brief Reload menu-visible parameters from config_store / NVS. */
    void menu_reload_from_nvm(void);

    /** @brief Trigger the Confirm action on the active screen. */
    void menu_on_confirm(void);

    /** @brief Trigger the Back/Cancel action on the active screen. */
    void menu_on_back(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_MENU_H */
