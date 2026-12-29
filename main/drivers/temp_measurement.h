/**
 * @file temp_measurement.h
 * @brief Background temperature measurement task with EMA filtering and fault hysteresis.
 */

#ifndef TEMP_MEASUREMENT_H
#define TEMP_MEASUREMENT_H

#include <stdbool.h>
#include <stdint.h>

/** @brief Maximum age [ms] before the last successful reading expires. */
#define TEMP_SENSOR_VALID_MAX_AGE_MS 3000U

/** @brief Consecutive failed reads required before valid becomes false. */
#define TEMP_SENSOR_FAILURES_BEFORE_INVALID 3U

/** @brief Point-in-time temperature measurement snapshot. */
typedef struct
{
    float temp_c;                  /**< EMA-filtered temperature [C], or NAN. */
    float raw_c;                   /**< Raw temperature [C], or NAN. */
    bool valid;                    /**< True when sensor is healthy and fresh. */
    uint32_t age_ms;               /**< Age since last success [ms], or UINT32_MAX. */
    uint32_t consecutive_failures; /**< Failures since last successful read. */
    uint32_t success_count;
    uint32_t failed_count;
} temp_snapshot_t;

/** @brief Initialize the sensor and start the background measurement task. */
bool temp_measurement_init(void);

/**
 * @brief Copy the latest measurement snapshot (task-safe).
 * @return true if filled from live state, false if out is NULL or uninitialized.
 */
bool temp_measurement_get_snapshot(temp_snapshot_t *out);

/** @return Last EMA-filtered temperature [C], or NAN. Prefer get_snapshot() for control. */
float temp_measurement_get_temp(void);

/** @return true if sensor initialized and has not exceeded the failure threshold. */
bool temp_measurement_is_available(void);

/** @return Last raw unfiltered temperature [C], or NAN. */
float temp_measurement_get_raw_temp(void);

#endif /* TEMP_MEASUREMENT_H */
