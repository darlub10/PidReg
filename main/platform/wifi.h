#ifndef WIFI_H
#define WIFI_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "esp_netif.h"

typedef enum
{
    WIFI_APP_MODE_AP = 0,
    WIFI_APP_MODE_STA = 1
} wifi_app_mode_t;

typedef struct
{
    wifi_app_mode_t mode;
    char ssid[33];
    char password[64];
    char ap_password[64]; /**< Custom device AP password; empty uses Kconfig default. */
} wifi_settings_t;

/**
 * @brief Initialise Wi-Fi in the configured AP or station mode.
 */
void wifi_init(void);

/** @return The active Wi-Fi netif, or NULL if initialization failed. */
esp_netif_t *wifi_netif(void);

/** Load saved Wi-Fi settings without mutating NVS; defaults to AP mode. */
esp_err_t wifi_settings_load(wifi_settings_t *settings);

/** Save Wi-Fi settings in a separate NVS namespace that survives firmware updates. */
esp_err_t wifi_settings_save(const wifi_settings_t *settings);

/** Switch saved mode to AP (keeping saved passwords) and schedule a clean reboot. */
esp_err_t wifi_reset_to_ap(void);

/** Schedule a non-blocking reboot via esp_timer so HTTP/UI tasks can return cleanly. */
void wifi_schedule_restart(uint32_t delay_ms);

/** Get display-safe current mode, address, and AP password (never router password). */
void wifi_get_display_details(char *mode,
                              size_t mode_size,
                              char *ssid,
                              size_t ssid_size,
                              char *ip,
                              size_t ip_size,
                              char *ap_password,
                              size_t password_size);

/** Get a display-safe link status: AP READY, CONNECTING, CONNECTED,
 * RETRYING, or AP FALLBACK. */
void wifi_get_connection_status(char *status, size_t status_size);

/** @return true while joining or retrying the configured router network. */
bool wifi_is_connecting(void);

/** @return true when currently operating in AP mode (configured or fallback). */
bool wifi_is_ap_mode(void);

#endif /* WIFI_H */
