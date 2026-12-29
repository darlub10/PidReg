/**
 * @file app_wdg.h
 * @brief Application task watchdog with safe relay shutdown on stall.
 */

#ifndef APP_WDG_H
#define APP_WDG_H

#include "esp_err.h"

#ifdef __cplusplus
extern "C"
{
#endif

    /** @brief Monitored task identifiers. */
    typedef enum
    {
        APP_WDG_TASK_REGULATION = 0,
        APP_WDG_TASK_LED,
        APP_WDG_TASK_DISPLAY,
        APP_WDG_TASK_TEMP_MEAS,
        APP_WDG_TASK_LOG_WS,
        APP_WDG_TASK_MAX
    } app_wdg_task_id_t;

    /** @brief Initialize the application watchdog timer. */
    esp_err_t app_wdg_init(void);

    /** @brief Report that the given task is alive. */
    void app_wdg_feed(app_wdg_task_id_t task_id);

#ifdef __cplusplus
}
#endif

#endif /* APP_WDG_H */
