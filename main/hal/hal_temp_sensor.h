/**
 * @file hal_temp_sensor.h
 * @brief Thin HAL seam wrapping the MAX6675 temperature sensor driver.
 */

#ifndef TEMP_SENSOR_HAL_H
#define TEMP_SENSOR_HAL_H

#include <stdbool.h>
#include <stdint.h>
#include "MAX6675_TempSensor.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C"
{
#endif

#define TEMP_SENSOR_TYPE "MAX6675"

    /** @brief Initialize the temperature sensor. */
    static inline esp_err_t temp_sensor_init(void)
    {
        return max6675_init();
    }

    /** @brief Validate sensor readiness before reading a conversion. */
    static inline esp_err_t temp_sensor_start_conversion(void)
    {
        return max6675_start_conversion();
    }

    /** @brief Read the latest temperature conversion result [C]. */
    static inline esp_err_t temp_sensor_read_result(float *temp_c)
    {
        return max6675_read_result(temp_c);
    }

    /** @brief Blocking read helper (deprecated). */
    static inline esp_err_t temp_sensor_read_primary(float *temp_c)
    {
        return max6675_read_primary(temp_c);
    }

    /** @return Last valid temperature reading [C], or NAN. */
    static inline float temp_sensor_get_last_reading(void)
    {
        return max6675_get_last_reading();
    }

    /** @return true if the sensor is initialized and available. */
    static inline bool temp_sensor_is_available(void)
    {
        return max6675_is_available();
    }

    /** @brief Copy read success/failure counters (either pointer may be NULL). */
    static inline void temp_sensor_get_stats(uint32_t *success, uint32_t *failed)
    {
        max6675_get_stats(success, failed);
    }

    /** @brief Reset read success/failure counters. */
    static inline void temp_sensor_reset_stats(void)
    {
        max6675_reset_stats();
    }

#ifdef __cplusplus
}
#endif

#endif /* TEMP_SENSOR_HAL_H */
