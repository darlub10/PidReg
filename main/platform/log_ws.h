/**
 * @file log_ws.h
 * @brief WebSocket endpoint (/log) for streaming PID telemetry batches.
 */

#ifndef LOG_WS_H
#define LOG_WS_H

#include "esp_err.h"
#include "esp_http_server.h"

#ifdef __cplusplus
extern "C"
{
#endif

    /** @brief Register the /log WebSocket handler on the HTTP server. */
    esp_err_t pid_log_ws_register(httpd_handle_t server);

#ifdef __cplusplus
}
#endif

#endif /* LOG_WS_H */
