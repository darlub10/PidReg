/**
 * @file MAX6675_TempSensor.h
 * @brief MAX6675 K-type thermocouple SPI driver (0..1023.75 C, 0.25 C/LSB).
 *
 * Pin assignments come from Kconfig (main/Kconfig.projbuild).
 */

#ifndef MAX6675_TEMPSENSOR_H
#define MAX6675_TEMPSENSOR_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C"
{
#endif

    /** @brief Initialize SPI and CS pin for the MAX6675 (idempotent). */
    esp_err_t max6675_init(void);

    /** @brief Validate sensor readiness (MAX6675 converts continuously; wait >= 250 ms). */
    esp_err_t max6675_start_conversion(void);

    /**
 * @brief Read the latest conversion result via SPI.
 * @return ESP_OK, ESP_ERR_INVALID_STATE, ESP_ERR_NOT_FOUND (open circuit),
 *         or ESP_ERR_INVALID_RESPONSE.
 */
    esp_err_t max6675_read_result(float *temp_c);

    /** @brief Blocking read helper (deprecated; use start_conversion + read_result). */
    esp_err_t max6675_read_primary(float *temp_c);

    /** @return Last valid temperature [C], or NAN if none yet. */
    float max6675_get_last_reading(void);

    /** @return true if the sensor initialized successfully. */
    bool max6675_is_available(void);

    /** @brief Copy read success/failure counters (either pointer may be NULL). */
    void max6675_get_stats(uint32_t *success, uint32_t *failed);

    /** @brief Reset read success/failure counters to zero. */
    void max6675_reset_stats(void);

#ifdef __cplusplus
}
#endif

#endif /* MAX6675_TEMPSENSOR_H */
