/**
 * @file api_handlers.h
 * @brief HTTP JSON/form API endpoint handlers.
 */

#ifndef API_HANDLERS_H
#define API_HANDLERS_H

#include "esp_http_server.h"

/** @brief POST /on - start regulation in the configured mode. */
esp_err_t on_post_handler(httpd_req_t *req);

/** @brief POST /off - stop regulation and clear any latched fault. */
esp_err_t off_post_handler(httpd_req_t *req);

/** @brief POST /set - validate and store profile points in RAM. */
esp_err_t set_post_handler(httpd_req_t *req);

/** @brief POST /save - persist points, PID, and PWM settings to NVS. */
esp_err_t save_post_handler(httpd_req_t *req);

/** @brief GET /point - return point-mode parameters. */
esp_err_t point_get_handler(httpd_req_t *req);

/** @brief POST /point - save point-mode parameters. */
esp_err_t point_post_handler(httpd_req_t *req);

/** @brief GET /mode - return regulation mode. */
esp_err_t mode_get_handler(httpd_req_t *req);

/** @brief POST /mode - save regulation mode. */
esp_err_t mode_post_handler(httpd_req_t *req);

/** @brief POST /wifi - save Wi-Fi settings and schedule reboot. */
esp_err_t wifi_save_post_handler(httpd_req_t *req);

/** @brief GET /pid - return active PID/PWM and safety parameters. */
esp_err_t pid_get_handler(httpd_req_t *req);

/** @brief POST /step_test - start a bounded open-loop step test. */
esp_err_t step_test_post_handler(httpd_req_t *req);

/** @brief POST /autotune - start relay-feedback autotuning. */
esp_err_t autotune_post_handler(httpd_req_t *req);

/** @brief GET /autotune - return autotune status and results. */
esp_err_t autotune_get_handler(httpd_req_t *req);

/** @brief GET /status - return live regulation status JSON. */
esp_err_t status_json_handler(httpd_req_t *req);

/** @brief GET /profile - return the active temperature profile JSON. */
esp_err_t profile_json_handler(httpd_req_t *req);

#endif /* API_HANDLERS_H */
