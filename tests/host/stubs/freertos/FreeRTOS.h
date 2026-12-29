/* Host stub for FreeRTOS.h - only what config_store.c uses. */
#ifndef FREERTOS_H_STUB
#define FREERTOS_H_STUB

#include <stdint.h>

typedef uint32_t TickType_t;
typedef void *SemaphoreHandle_t;

#define portMAX_DELAY ((TickType_t)0xffffffffUL)

#endif /* FREERTOS_H_STUB */
