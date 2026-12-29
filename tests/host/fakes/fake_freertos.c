/**
 * @file fake_freertos.c
 * @brief No-op FreeRTOS semaphore stubs + esp_err_to_name for host tests.
 * Single-threaded test processes need no real locking.
 */

#include "esp_err.h"
#include "freertos/semphr.h"

static int s_dummy_mutex;

SemaphoreHandle_t xSemaphoreCreateMutex(void)
{
    return (SemaphoreHandle_t)&s_dummy_mutex;
}

int xSemaphoreTake(SemaphoreHandle_t semaphore, TickType_t ticks_to_wait)
{
    (void)semaphore;
    (void)ticks_to_wait;
    return 1; /* pdTRUE */
}

int xSemaphoreGive(SemaphoreHandle_t semaphore)
{
    (void)semaphore;
    return 1; /* pdTRUE */
}

const char *esp_err_to_name(esp_err_t err)
{
    (void)err;
    return "ESP_ERR";
}
