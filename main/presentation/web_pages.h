/**
 * @file web_pages.h
 * @brief HTML page handlers (/, /config, /wifi).
 */

#ifndef WEB_PAGES_H
#define WEB_PAGES_H

#include "esp_http_server.h"

/** @brief GET / - regulation status and control page. */
esp_err_t web_page_home_get(httpd_req_t *req);

/** @brief GET /config - profile, PID, and safety settings page. */
esp_err_t web_page_config_get(httpd_req_t *req);

/** @brief GET /wifi - Wi-Fi mode and credentials page. */
esp_err_t web_page_wifi_get(httpd_req_t *req);

#endif /* WEB_PAGES_H */
