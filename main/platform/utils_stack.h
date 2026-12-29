/**
 * @file utils_stack.h
 * @brief Optional FreeRTOS task stack high-water-mark monitoring macros.
 */

#ifndef UTILS_STACK_H
#define UTILS_STACK_H

#include "sdkconfig.h"

#ifdef CONFIG_STACK_MONITOR_ENABLE

    #include "freertos/FreeRTOS.h"
    #include "freertos/task.h"
    #include "esp_log.h"

/** @brief Stack high-water-mark tracker state. */
typedef struct
{
    UBaseType_t min_hwm;
    uint32_t check_counter;
    bool initialized;
} stack_monitor_t;

    #define STACK_MONITOR_DECLARE(name) stack_monitor_t name = {0, 0, false}

    #define STACK_MONITOR_CHECK(tag, mon, interval)                                                \
        do                                                                                         \
        {                                                                                          \
            if (++(mon)->check_counter >= (interval))                                              \
            {                                                                                      \
                (mon)->check_counter = 0;                                                          \
                UBaseType_t _hwm = uxTaskGetStackHighWaterMark(NULL);                              \
                if (!(mon)->initialized || (_hwm < (mon)->min_hwm))                                \
                {                                                                                  \
                    (mon)->min_hwm = _hwm;                                                         \
                    (mon)->initialized = true;                                                     \
                }                                                                                  \
                ESP_LOGI("STACK",                                                                  \
                         "[%s] %u free (min: %u)",                                                 \
                         (tag),                                                                    \
                         (unsigned)_hwm,                                                           \
                         (unsigned)(mon)->min_hwm);                                                \
            }                                                                                      \
        } while (0)

    #define STACK_MONITOR_GET_MIN(mon) ((mon)->initialized ? (mon)->min_hwm : 0)

#else /* CONFIG_STACK_MONITOR_ENABLE */

typedef struct
{
    char dummy;
} stack_monitor_t;

    #define STACK_MONITOR_DECLARE(name) stack_monitor_t name = {0}
    #define STACK_MONITOR_CHECK(tag, mon, interval)                                                \
        do                                                                                         \
        {                                                                                          \
            (void)(tag);                                                                           \
            (void)(mon);                                                                           \
            (void)(interval);                                                                      \
        } while (0)
    #define STACK_MONITOR_GET_MIN(mon) (0)

#endif /* CONFIG_STACK_MONITOR_ENABLE */

#endif /* UTILS_STACK_H */
