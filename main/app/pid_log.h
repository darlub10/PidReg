/**
 * @file pid_log.h
 * @brief Lock-safe ring buffer for telemetry samples streamed over WebSocket.
 */

#ifndef PID_LOG_H
#define PID_LOG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C"
{
#endif

#define PID_LOG_BUFFER_CAPACITY   64U
#define PID_LOG_BATCH_MAX_SAMPLES 10U

    /** @brief Timestamped telemetry sample. */
    typedef struct
    {
        uint32_t ts_ms;
        float temp_c;
        bool regulating;
        bool step_test;
        uint8_t duty_percent;
        float setpoint_c;
    } pid_log_sample_t;

    /** @brief Input sample passed to pid_log_capture(). */
    typedef struct
    {
        float measured_c;
        bool regulating;
        bool step_test;
        uint8_t duty_percent;
        float setpoint_c;
    } pid_log_raw_sample_t;

    /** @brief Batch of samples sent in a single WebSocket message. */
    typedef struct
    {
        uint32_t seq;
        uint32_t timestamp_ms;
        size_t count;
        pid_log_sample_t samples[PID_LOG_BATCH_MAX_SAMPLES];
    } pid_log_batch_t;

    /** @brief Initialize the telemetry ring buffer. */
    esp_err_t pid_log_init(void);

    /** @brief Push one telemetry sample (drops oldest when full). */
    void pid_log_capture(const pid_log_raw_sample_t *raw_sample);

    /**
 * @brief Pop up to PID_LOG_BATCH_MAX_SAMPLES entries into batch_out.
 * @return true if at least one sample was copied.
 */
    bool pid_log_pop_batch(pid_log_batch_t *batch_out);

    /** @return true if buffered samples are waiting. */
    bool pid_log_has_samples(void);

    /** @return Total number of samples dropped due to buffer overflow. */
    uint32_t pid_log_dropped_count(void);

#ifdef __cplusplus
}
#endif

#endif /* PID_LOG_H */
