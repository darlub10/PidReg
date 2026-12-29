/**
 * @file regulation_types.h
 * @brief Shared profile types and limits (pure C, host-testable).
 */

#ifndef REGULATION_TYPES_H
#define REGULATION_TYPES_H

#include <stdint.h>

#define MAX_POINTS             10
#define REG_TEMP_MIN_C         (-50)
#define REG_TEMP_MAX_C         1000
#define REG_CURVE_TIME_MAX_MIN 1000000U

/** @brief Single linear temperature profile segment (whole-degree endpoints [C]). */
typedef struct
{
    uint8_t enabled;      /**< 0 = disabled, 1 = enabled. */
    uint32_t time_min;    /**< Segment duration [min]. */
    int16_t start_temp_c; /**< Start temperature [C] (-50..1000). */
    int16_t end_temp_c;   /**< End temperature [C] (-50..1000). */
} regulation_point_t;

#endif /* REGULATION_TYPES_H */
