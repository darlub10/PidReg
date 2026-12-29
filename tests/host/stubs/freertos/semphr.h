/* Host stub for FreeRTOS semphr.h - single-threaded host tests, the
 * fake implementations in tests/host/fakes/fake_freertos.c are no-ops
 * returning a dummy handle. */
#ifndef SEMPHR_H_STUB
#define SEMPHR_H_STUB

#include "freertos/FreeRTOS.h"

SemaphoreHandle_t xSemaphoreCreateMutex(void);
int xSemaphoreTake(SemaphoreHandle_t semaphore, TickType_t ticks_to_wait);
int xSemaphoreGive(SemaphoreHandle_t semaphore);

#endif /* SEMPHR_H_STUB */
