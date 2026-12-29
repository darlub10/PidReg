/* Host stub for ESP-IDF esp_err.h - just enough for config_store.c and
 * the headers it pulls in (temp_reg.h, nvm_param.h, config_store.h).
 * Error VALUES differ from the real IDF; tests/XML must not depend on
 * numeric values, only on identity (== ESP_OK etc.). */
#ifndef ESP_ERR_H_STUB
#define ESP_ERR_H_STUB

typedef int esp_err_t;

#define ESP_OK 0
#define ESP_FAIL -1
#define ESP_ERR_NO_MEM 0x101
#define ESP_ERR_INVALID_ARG 0x102
#define ESP_ERR_INVALID_STATE 0x103
#define ESP_ERR_NOT_FOUND 0x105
#define ESP_ERR_INVALID_VERSION 0x106
#define ESP_ERR_NVS_NOT_FOUND 0x110

const char *esp_err_to_name(esp_err_t err);

#endif /* ESP_ERR_H_STUB */
