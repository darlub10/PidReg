/**
 * @file wifi.c
 * @brief Wi-Fi AP/STA startup, retry/fallback logic, and NVS settings.
 */

#include <stdio.h>
#include <string.h>
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_wifi_types.h"
#include "lwip/inet.h"
#include "nvs.h"
#include "wifi.h"
#include "wifi_build_config.h"

static const char *TAG = "WIFI";
static const char *WIFI_NVS_NAMESPACE = "wifi_cfg";
static const uint8_t STA_FAILURES_BEFORE_AP = 6;
static const uint32_t STA_RETRY_BACKOFF_BASE_MS = 2000;
static const uint32_t STA_RETRY_BACKOFF_MAX_MS = 10000;
static const uint32_t STA_FALLBACK_RECHECK_MS = 60000;

#ifndef CONFIG_WIFI_AP_SSID
    #define CONFIG_WIFI_AP_SSID "ESP32C6-AP"
#endif
#ifndef CONFIG_WIFI_AP_PASSWORD
    #define CONFIG_WIFI_AP_PASSWORD "haslo1234"
#endif
#ifndef CONFIG_WIFI_AP_CHANNEL
    #define CONFIG_WIFI_AP_CHANNEL 1
#endif
#ifndef CONFIG_WIFI_AP_MAX_CONN
    #define CONFIG_WIFI_AP_MAX_CONN 4
#endif

static esp_netif_t *s_ap_netif;
static esp_netif_t *s_sta_netif;
static wifi_settings_t s_settings = {.mode = WIFI_APP_MODE_AP};
static volatile bool s_active_ap = true;
static volatile uint8_t s_sta_failures = 0;
static volatile int s_ap_clients = 0;
static esp_timer_handle_t s_reconnect_timer;
static esp_timer_handle_t s_fallback_recheck_timer;
static esp_timer_handle_t s_restart_timer;

typedef enum
{
    WIFI_LINK_AP_READY,
    WIFI_LINK_CONNECTING,
    WIFI_LINK_CONNECTED,
    WIFI_LINK_RETRYING,
    WIFI_LINK_AP_FALLBACK
} wifi_link_status_t;

static volatile wifi_link_status_t s_link_status = WIFI_LINK_AP_READY;

static const char *effective_ap_password(void)
{
    return (s_settings.ap_password[0] != '\0') ? s_settings.ap_password : CONFIG_WIFI_AP_PASSWORD;
}

static bool password_len_valid(const char *password)
{
    size_t len = strnlen(password, 64);
    return len < 64 && (len == 0 || len >= 8);
}

static bool settings_valid(const wifi_settings_t *settings)
{
    if (settings == NULL ||
        (settings->mode != WIFI_APP_MODE_AP && settings->mode != WIFI_APP_MODE_STA))
    {
        return false;
    }

    size_t ssid_len = strnlen(settings->ssid, sizeof(settings->ssid));
    return ssid_len < sizeof(settings->ssid) &&
           (settings->mode != WIFI_APP_MODE_STA || ssid_len > 0) &&
           password_len_valid(settings->password) && password_len_valid(settings->ap_password);
}

static void fill_build_defaults(wifi_settings_t *settings)
{
    *settings = (wifi_settings_t){.mode = WIFI_APP_MODE_AP};
    if (PIDREG_WIFI_MODE_STA)
    {
        settings->mode = WIFI_APP_MODE_STA;
        snprintf(settings->ssid, sizeof(settings->ssid), "%s", PIDREG_BUILD_WIFI_SSID);
        snprintf(settings->password, sizeof(settings->password), "%s", PIDREG_BUILD_WIFI_PASSWORD);
    }
}

esp_err_t wifi_settings_load(wifi_settings_t *settings)
{
    if (settings == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    fill_build_defaults(settings);

    nvs_handle_t handle;
    esp_err_t err = nvs_open(WIFI_NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND)
    {
        return ESP_OK;
    }
    if (err != ESP_OK)
    {
        return err;
    }

    uint8_t mode = (uint8_t)settings->mode;
    err = nvs_get_u8(handle, "mode", &mode);
    if (err == ESP_ERR_NVS_NOT_FOUND)
    {
        err = ESP_OK;
    }
    if (err == ESP_OK)
    {
        settings->mode = (wifi_app_mode_t)mode;
        size_t size = sizeof(settings->ssid);
        esp_err_t ssid_err = nvs_get_str(handle, "ssid", settings->ssid, &size);
        if (ssid_err != ESP_OK && ssid_err != ESP_ERR_NVS_NOT_FOUND)
        {
            err = ssid_err;
        }
        size = sizeof(settings->password);
        esp_err_t password_err = nvs_get_str(handle, "password", settings->password, &size);
        if (password_err != ESP_OK && password_err != ESP_ERR_NVS_NOT_FOUND)
        {
            err = password_err;
        }
        size = sizeof(settings->ap_password);
        esp_err_t ap_pass_err = nvs_get_str(handle, "ap_pass", settings->ap_password, &size);
        if (ap_pass_err != ESP_OK && ap_pass_err != ESP_ERR_NVS_NOT_FOUND)
        {
            err = ap_pass_err;
        }
    }
    nvs_close(handle);

    if (err != ESP_OK)
    {
        return err;
    }
    if (!settings_valid(settings))
    {
        ESP_LOGW(TAG, "Saved Wi-Fi settings are invalid; using AP mode");
        *settings = (wifi_settings_t){.mode = WIFI_APP_MODE_AP};
    }
    return ESP_OK;
}

esp_err_t wifi_settings_save(const wifi_settings_t *settings)
{
    if (!settings_valid(settings))
    {
        return ESP_ERR_INVALID_ARG;
    }

    nvs_handle_t handle;
    esp_err_t err = nvs_open(WIFI_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK)
    {
        return err;
    }
    err = nvs_set_u8(handle, "mode", (uint8_t)settings->mode);
    if (err == ESP_OK)
    {
        err = nvs_set_str(handle, "ssid", settings->ssid);
    }
    if (err == ESP_OK)
    {
        err = nvs_set_str(handle, "password", settings->password);
    }
    if (err == ESP_OK)
    {
        err = nvs_set_str(handle, "ap_pass", settings->ap_password);
    }
    if (err == ESP_OK)
    {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}

static void restart_timer_cb(void *arg)
{
    (void)arg;
    esp_restart();
}

void wifi_schedule_restart(uint32_t delay_ms)
{
    if (s_restart_timer == NULL)
    {
        const esp_timer_create_args_t args = {
            .callback = restart_timer_cb,
            .name = "wifi_restart",
        };
        if (esp_timer_create(&args, &s_restart_timer) != ESP_OK)
        {
            ESP_LOGW(TAG, "Could not create restart timer; restarting immediately");
            esp_restart();
            return;
        }
    }
    esp_timer_stop(s_restart_timer);
    if (esp_timer_start_once(s_restart_timer, (uint64_t)delay_ms * 1000ULL) != ESP_OK)
    {
        esp_restart();
    }
}

esp_err_t wifi_reset_to_ap(void)
{
    wifi_settings_t settings;
    esp_err_t err = wifi_settings_load(&settings);
    if (err != ESP_OK)
    {
        settings = (wifi_settings_t){.mode = WIFI_APP_MODE_AP};
    }
    settings.mode = WIFI_APP_MODE_AP;
    err = wifi_settings_save(&settings);
    if (err != ESP_OK)
    {
        return err;
    }
    ESP_LOGI(TAG, "Wi-Fi mode reset to AP; restarting");
    wifi_schedule_restart(700);
    return ESP_OK;
}

static void seed_env_defaults_if_missing(void)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(WIFI_NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err == ESP_OK)
    {
        nvs_close(handle);
        return;
    }
    if (err != ESP_ERR_NVS_NOT_FOUND)
    {
        ESP_LOGW(TAG, "Could not probe %s namespace: %s", WIFI_NVS_NAMESPACE, esp_err_to_name(err));
        return;
    }

    wifi_settings_t defaults;
    fill_build_defaults(&defaults);
    if (defaults.mode == WIFI_APP_MODE_STA && settings_valid(&defaults))
    {
        err = wifi_settings_save(&defaults);
        if (err != ESP_OK)
        {
            ESP_LOGE(TAG, "Failed to save .env Wi-Fi defaults to NVS: %s", esp_err_to_name(err));
        }
        else
        {
            ESP_LOGI(TAG, "Seeded first-boot STA defaults from .env into NVS");
        }
    }
}

static esp_err_t configure_ap(void)
{
    const char *ap_password = effective_ap_password();
    wifi_config_t ap_config = {
        .ap =
            {
                .ssid = CONFIG_WIFI_AP_SSID,
                .ssid_len = strlen(CONFIG_WIFI_AP_SSID),
                .channel = CONFIG_WIFI_AP_CHANNEL,
                .max_connection = CONFIG_WIFI_AP_MAX_CONN,
                .authmode = WIFI_AUTH_WPA_WPA2_PSK,
                .pmf_cfg = {.required = false},
            },
    };
    snprintf((char *)ap_config.ap.password, sizeof(ap_config.ap.password), "%s", ap_password);
    if (ap_password[0] == '\0')
    {
        ap_config.ap.authmode = WIFI_AUTH_OPEN;
    }
    return esp_wifi_set_config(WIFI_IF_AP, &ap_config);
}

static void configure_sta(void)
{
    wifi_config_t sta_config = {0};
    memcpy(sta_config.sta.ssid, s_settings.ssid, strlen(s_settings.ssid));
    memcpy(sta_config.sta.password, s_settings.password, strlen(s_settings.password));
    sta_config.sta.threshold.authmode =
        (s_settings.password[0] != '\0') ? WIFI_AUTH_WPA_WPA2_PSK : WIFI_AUTH_OPEN;
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta_config));
}

static void reconnect_timer_cb(void *arg)
{
    (void)arg;
    if (s_active_ap || s_settings.mode != WIFI_APP_MODE_STA)
    {
        return;
    }
    esp_err_t err = esp_wifi_connect();
    if (err != ESP_OK)
    {
        ESP_LOGW(TAG, "Delayed router reconnect attempt failed: %s", esp_err_to_name(err));
    }
}

static void fallback_recheck_timer_cb(void *arg)
{
    (void)arg;
    if (s_settings.mode != WIFI_APP_MODE_STA || !s_active_ap)
    {
        return;
    }
    if (s_ap_clients > 0)
    {
        ESP_LOGD(
            TAG, "AP fallback recheck deferred (%d AP client(s) connected)", (int)s_ap_clients);
        esp_timer_start_once(s_fallback_recheck_timer, (uint64_t)STA_FALLBACK_RECHECK_MS * 1000ULL);
        return;
    }

    ESP_LOGI(TAG, "Retrying configured router from AP fallback");
    esp_err_t err = esp_wifi_set_mode(WIFI_MODE_STA);
    if (err != ESP_OK)
    {
        ESP_LOGW(TAG, "Could not switch back to STA mode: %s", esp_err_to_name(err));
        esp_timer_start_once(s_fallback_recheck_timer, (uint64_t)STA_FALLBACK_RECHECK_MS * 1000ULL);
        return;
    }
    s_sta_failures = 0;
    s_active_ap = false;
    s_link_status = WIFI_LINK_RETRYING;
    err = esp_wifi_connect();
    if (err != ESP_OK)
    {
        ESP_LOGW(TAG, "Router recheck connect failed: %s", esp_err_to_name(err));
    }
}

static void schedule_sta_reconnect(uint8_t failure_count)
{
    uint32_t delay_ms = STA_RETRY_BACKOFF_BASE_MS * (uint32_t)failure_count;
    if (delay_ms > STA_RETRY_BACKOFF_MAX_MS)
    {
        delay_ms = STA_RETRY_BACKOFF_MAX_MS;
    }
    if (s_reconnect_timer != NULL)
    {
        esp_timer_stop(s_reconnect_timer);
        if (esp_timer_start_once(s_reconnect_timer, (uint64_t)delay_ms * 1000ULL) == ESP_OK)
        {
            ESP_LOGI(TAG,
                     "Retrying router in %lu ms (attempt %u/%u)",
                     (unsigned long)delay_ms,
                     (unsigned)failure_count,
                     (unsigned)STA_FAILURES_BEFORE_AP);
            return;
        }
    }
    esp_err_t err = esp_wifi_connect();
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Router reconnect attempt failed: %s", esp_err_to_name(err));
    }
}

static void use_ap_fallback(void)
{
    if (s_active_ap)
    {
        return;
    }

    ESP_LOGW(TAG, "Router connection failed; falling back to device AP");
    if (s_reconnect_timer != NULL)
    {
        esp_timer_stop(s_reconnect_timer);
    }
    esp_err_t err = esp_wifi_set_mode(WIFI_MODE_AP);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to switch Wi-Fi to AP fallback mode: %s", esp_err_to_name(err));
        return;
    }
    err = configure_ap();
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to configure AP fallback: %s", esp_err_to_name(err));
    }
    s_active_ap = true;
    s_link_status = WIFI_LINK_AP_FALLBACK;

    if (s_fallback_recheck_timer != NULL)
    {
        esp_timer_stop(s_fallback_recheck_timer);
        esp_timer_start_once(s_fallback_recheck_timer, (uint64_t)STA_FALLBACK_RECHECK_MS * 1000ULL);
    }

    esp_netif_ip_info_t ip_info;
    char ip_str[16];
    if (esp_netif_get_ip_info(s_ap_netif, &ip_info) == ESP_OK)
    {
        inet_ntoa_r(ip_info.ip.addr, ip_str, sizeof(ip_str));
        ESP_LOGI(TAG, "AP IP Address: %s", ip_str);
    }
}

static void wifi_event_handler(void *arg,
                               esp_event_base_t event_base,
                               int32_t event_id,
                               void *event_data)
{
    (void)arg;

    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_AP_STACONNECTED)
    {
        s_ap_clients++;
    }
    else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_AP_STADISCONNECTED)
    {
        if (s_ap_clients > 0)
        {
            s_ap_clients--;
        }
    }
    else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START)
    {
        esp_err_t err = esp_wifi_connect();
        if (err != ESP_OK)
        {
            ESP_LOGE(TAG, "Initial router connection attempt failed: %s", esp_err_to_name(err));
        }
    }
    else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED)
    {
        if (s_active_ap)
        {
            return; // Ignore disconnect event triggered by intentional fallback to AP
        }
        const wifi_event_sta_disconnected_t *event = event_data;
        ESP_LOGW(TAG, "Disconnected from router (reason %d)", event->reason);
        s_link_status = WIFI_LINK_RETRYING;
        uint8_t failures = (uint8_t)(s_sta_failures + 1);
        s_sta_failures = failures;
        if (failures >= STA_FAILURES_BEFORE_AP)
        {
            use_ap_fallback();
            return;
        }
        schedule_sta_reconnect(failures);
    }
    else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP)
    {
        const ip_event_got_ip_t *event = event_data;
        char ip_str[16];
        s_sta_failures = 0;
        s_active_ap = false;
        s_link_status = WIFI_LINK_CONNECTED;
        if (s_reconnect_timer != NULL)
        {
            esp_timer_stop(s_reconnect_timer);
        }
        if (s_fallback_recheck_timer != NULL)
        {
            esp_timer_stop(s_fallback_recheck_timer);
        }
        inet_ntoa_r(event->ip_info.ip.addr, ip_str, sizeof(ip_str));
        ESP_LOGI(TAG, "Connected to router; STA IP Address: %s", ip_str);
    }
}

void wifi_init(void)
{
    seed_env_defaults_if_missing();

    esp_err_t err = wifi_settings_load(&s_settings);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Could not load Wi-Fi settings: %s; using AP mode", esp_err_to_name(err));
        s_settings = (wifi_settings_t){.mode = WIFI_APP_MODE_AP};
    }

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    s_ap_netif = esp_netif_create_default_wifi_ap();
    if (s_ap_netif == NULL)
    {
        ESP_LOGE(TAG, "Failed to create device AP netif");
        return;
    }
    if (s_settings.mode == WIFI_APP_MODE_STA)
    {
        s_sta_netif = esp_netif_create_default_wifi_sta();
        if (s_sta_netif == NULL)
        {
            ESP_LOGE(TAG, "Failed to create router station netif; using AP mode");
            s_settings.mode = WIFI_APP_MODE_AP;
        }
    }

    wifi_init_config_t init_config = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init_config));

    esp_event_handler_instance_t wifi_handler;
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, &wifi_handler));

    if (s_settings.mode == WIFI_APP_MODE_STA)
    {
        const esp_timer_create_args_t reconnect_args = {
            .callback = reconnect_timer_cb,
            .name = "wifi_reconnect",
        };
        const esp_timer_create_args_t recheck_args = {
            .callback = fallback_recheck_timer_cb,
            .name = "wifi_recheck",
        };
        ESP_ERROR_CHECK(esp_timer_create(&reconnect_args, &s_reconnect_timer));
        ESP_ERROR_CHECK(esp_timer_create(&recheck_args, &s_fallback_recheck_timer));

        esp_event_handler_instance_t ip_handler;
        ESP_ERROR_CHECK(esp_event_handler_instance_register(
            IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, &ip_handler));

        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
        configure_sta();
        s_active_ap = false;
        s_link_status = WIFI_LINK_CONNECTING;
        ESP_ERROR_CHECK(esp_wifi_start());
        ESP_LOGI(TAG, "Wi-Fi station started; joining configured router");
    }
    else
    {
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
        ESP_ERROR_CHECK(configure_ap());
        ESP_ERROR_CHECK(esp_wifi_start());
        s_active_ap = true;
        s_link_status = WIFI_LINK_AP_READY;
        ESP_LOGI(TAG,
                 "Wi-Fi AP started. SSID:%s channel:%d max_conn:%d",
                 CONFIG_WIFI_AP_SSID,
                 CONFIG_WIFI_AP_CHANNEL,
                 CONFIG_WIFI_AP_MAX_CONN);
        esp_netif_ip_info_t ip_info;
        char ip_str[16];
        if (esp_netif_get_ip_info(s_ap_netif, &ip_info) == ESP_OK)
        {
            inet_ntoa_r(ip_info.ip.addr, ip_str, sizeof(ip_str));
            ESP_LOGI(TAG, "AP IP Address: %s", ip_str);
        }
    }
}

void wifi_get_connection_status(char *status, size_t status_size)
{
    if (status == NULL || status_size == 0)
    {
        return;
    }

    switch (s_link_status)
    {
        case WIFI_LINK_AP_READY:
            snprintf(status, status_size, "AP READY");
            break;
        case WIFI_LINK_CONNECTING:
            snprintf(status, status_size, "CONNECTING");
            break;
        case WIFI_LINK_CONNECTED:
            snprintf(status, status_size, "CONNECTED");
            break;
        case WIFI_LINK_RETRYING:
            snprintf(status, status_size, "RETRYING");
            break;
        case WIFI_LINK_AP_FALLBACK:
            snprintf(status, status_size, "AP FALLBACK");
            break;
        default:
            snprintf(status, status_size, "UNKNOWN");
            break;
    }
}

bool wifi_is_connecting(void)
{
    return s_link_status == WIFI_LINK_CONNECTING || s_link_status == WIFI_LINK_RETRYING;
}

esp_netif_t *wifi_netif(void)
{
    return s_active_ap ? s_ap_netif : s_sta_netif;
}

bool wifi_is_ap_mode(void)
{
    return s_active_ap;
}

void wifi_get_display_details(char *mode,
                              size_t mode_size,
                              char *ssid,
                              size_t ssid_size,
                              char *ip,
                              size_t ip_size,
                              char *ap_password,
                              size_t password_size)
{
    bool ap = s_active_ap;
    if (mode != NULL && mode_size > 0)
    {
        snprintf(mode, mode_size, "%s", ap ? "AP" : "STA");
    }
    if (ssid != NULL && ssid_size > 0)
    {
        snprintf(ssid, ssid_size, "%s", ap ? CONFIG_WIFI_AP_SSID : s_settings.ssid);
    }
    if (ip != NULL && ip_size > 0)
    {
        snprintf(ip, ip_size, "Connecting");
        esp_netif_t *netif = ap ? s_ap_netif : s_sta_netif;
        esp_netif_ip_info_t ip_info;
        if (netif != NULL && esp_netif_get_ip_info(netif, &ip_info) == ESP_OK &&
            ip_info.ip.addr != 0)
        {
            inet_ntoa_r(ip_info.ip.addr, ip, ip_size);
        }
    }
    if (ap_password != NULL && password_size > 0)
    {
        snprintf(ap_password, password_size, "%s", ap ? effective_ap_password() : "");
    }
}
