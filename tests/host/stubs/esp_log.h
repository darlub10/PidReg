/* Host stub for ESP-IDF esp_log.h: all log macros compile away.
 * Plain casts keep -Wunused-variable quiet for tag/format args;
 * arguments are NOT evaluated (config_store only passes pure reads). */
#ifndef ESP_LOG_H_STUB
#define ESP_LOG_H_STUB

#define ESP_LOGE(tag, fmt, ...) ((void)(tag))
#define ESP_LOGW(tag, fmt, ...) ((void)(tag))
#define ESP_LOGI(tag, fmt, ...) ((void)(tag))
#define ESP_LOGD(tag, fmt, ...) ((void)(tag))
#define ESP_LOGV(tag, fmt, ...) ((void)(tag))

#endif /* ESP_LOG_H_STUB */
