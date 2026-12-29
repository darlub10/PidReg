/**
 * @file http_serv.c
 * @brief HTTP server startup and URI registration.
 */

#include "esp_log.h"
#include "esp_http_server.h"
#include "http_serv.h"
#include "web_pages.h"
#include "api_handlers.h"
#include "log_ws.h"

// Tag for logs
static const char *TAG = "ESP32C6-AP-HTTP";

// Configuration of URI handlers
static const httpd_uri_t home = {.uri = "/",
                                 .method = HTTP_GET,
                                 .handler = web_page_home_get,
                                 .user_ctx = NULL};

static const httpd_uri_t config_uri = {.uri = "/config",
                                       .method = HTTP_GET,
                                       .handler = web_page_config_get,
                                       .user_ctx = NULL};

static const httpd_uri_t wifi_uri = {.uri = "/wifi",
                                     .method = HTTP_GET,
                                     .handler = web_page_wifi_get,
                                     .user_ctx = NULL};

static const httpd_uri_t wifi_save_uri = {.uri = "/wifi/save",
                                          .method = HTTP_POST,
                                          .handler = wifi_save_post_handler,
                                          .user_ctx = NULL};

static const httpd_uri_t pid_get_uri = {.uri = "/pid",
                                        .method = HTTP_GET,
                                        .handler = pid_get_handler,
                                        .user_ctx = NULL};

static const httpd_uri_t step_test_uri = {.uri = "/step_test",
                                          .method = HTTP_POST,
                                          .handler = step_test_post_handler,
                                          .user_ctx = NULL};

static const httpd_uri_t autotune_get_uri = {.uri = "/autotune",
                                             .method = HTTP_GET,
                                             .handler = autotune_get_handler,
                                             .user_ctx = NULL};

static const httpd_uri_t autotune_post_uri = {.uri = "/autotune",
                                              .method = HTTP_POST,
                                              .handler = autotune_post_handler,
                                              .user_ctx = NULL};

static const httpd_uri_t on_uri = {.uri = "/on",
                                   .method = HTTP_POST,
                                   .handler = on_post_handler,
                                   .user_ctx = NULL};

static const httpd_uri_t off_uri = {.uri = "/off",
                                    .method = HTTP_POST,
                                    .handler = off_post_handler,
                                    .user_ctx = NULL};

static const httpd_uri_t set_uri = {.uri = "/set",
                                    .method = HTTP_POST,
                                    .handler = set_post_handler,
                                    .user_ctx = NULL};

static const httpd_uri_t save_post = {.uri = "/save",
                                      .method = HTTP_POST,
                                      .handler = save_post_handler,
                                      .user_ctx = NULL};

static const httpd_uri_t status_uri = {.uri = "/status",
                                       .method = HTTP_GET,
                                       .handler = status_json_handler,
                                       .user_ctx = NULL};

static const httpd_uri_t profile_uri = {.uri = "/profile",
                                        .method = HTTP_GET,
                                        .handler = profile_json_handler,
                                        .user_ctx = NULL};

static const httpd_uri_t point_get_uri = {.uri = "/point",
                                          .method = HTTP_GET,
                                          .handler = point_get_handler,
                                          .user_ctx = NULL};

static const httpd_uri_t point_post_uri = {.uri = "/point",
                                           .method = HTTP_POST,
                                           .handler = point_post_handler,
                                           .user_ctx = NULL};

static const httpd_uri_t mode_get_uri = {.uri = "/mode",
                                         .method = HTTP_GET,
                                         .handler = mode_get_handler,
                                         .user_ctx = NULL};

static const httpd_uri_t mode_post_uri = {.uri = "/mode",
                                          .method = HTTP_POST,
                                          .handler = mode_post_handler,
                                          .user_ctx = NULL};

// Register the new handlers in start_webserver()
httpd_handle_t start_webserver(void)
{
    httpd_handle_t server = NULL;
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 80;
    config.lru_purge_enable = true;
    config.max_uri_handlers = 24; // Accommodate all HTTP + WS handlers
    // Handlers in this project build HTML and parse JSON; the default (often 4KB) can overflow.
    config.stack_size = 8192;

    if (httpd_start(&server, &config) == ESP_OK)
    {
        ESP_LOGI(TAG, "Registering URI handlers...");
        httpd_register_uri_handler(server, &home);
        httpd_register_uri_handler(server, &config_uri);
        httpd_register_uri_handler(server, &wifi_uri);
        httpd_register_uri_handler(server, &wifi_save_uri);
        httpd_register_uri_handler(server, &pid_get_uri);
        httpd_register_uri_handler(server, &step_test_uri);
        httpd_register_uri_handler(server, &autotune_get_uri);
        httpd_register_uri_handler(server, &autotune_post_uri);
        httpd_register_uri_handler(server, &on_uri);
        httpd_register_uri_handler(server, &off_uri);
        httpd_register_uri_handler(server, &set_uri);
        httpd_register_uri_handler(server, &save_post);
        httpd_register_uri_handler(server, &status_uri);
        ESP_LOGI(TAG, "Registering /profile handler...");
        esp_err_t ret = httpd_register_uri_handler(server, &profile_uri);
        if (ret == ESP_OK)
        {
            ESP_LOGI(TAG, "/profile handler registered successfully");
        }
        // Register new Point and Mode handlers
        httpd_register_uri_handler(server, &point_get_uri);
        httpd_register_uri_handler(server, &point_post_uri);
        httpd_register_uri_handler(server, &mode_get_uri);
        httpd_register_uri_handler(server, &mode_post_uri);
        ESP_LOGI(TAG, "Point and Mode handlers registered");

        esp_err_t ws_err = pid_log_ws_register(server);
        if (ws_err != ESP_OK)
        {
            ESP_LOGW(
                TAG, "Failed to register /log WebSocket endpoint: %s", esp_err_to_name(ws_err));
        }

        ESP_LOGI(TAG, "HTTP server started successfully");
        return server;
    }
    else
    {
        ESP_LOGE(TAG, "HTTP server start failed");
        return NULL;
    }
}
