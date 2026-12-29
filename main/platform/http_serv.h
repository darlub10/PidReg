/**
 * @file http_serv.h
 * @brief HTTP server startup and URI registration (port 80).
 *
 * Note: mutating endpoints have no app-level auth or TLS; use STA mode only
 * on a trusted network.
 */

#ifndef HTTP_SERV_H
#define HTTP_SERV_H

#include "esp_http_server.h"

/** @brief Start the HTTP server and register all URI handlers (NULL on failure). */
httpd_handle_t start_webserver(void);

#endif /* HTTP_SERV_H */
