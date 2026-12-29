/**
 * @file pid_controller.h
 * @brief Pure-C PID controller (derivative-on-measurement, conditional integration).
 */

#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

/** @brief PID controller parameters and runtime state. */
typedef struct
{
    float Kp;
    float Ki;
    float Kd;
    float dt; /**< Default sampling period [s]. */
    float integral;
    float prevError;
    float prevMeasurement;
    float prevDeriv;
    float outMin; /**< Minimum output [%]. */
    float outMax; /**< Maximum output [%]. */
    float alpha;  /**< Legacy derivative filter weight (used when deriv_tau_s <= 0). */
    bool initialized;
    float deriv_tau_s;     /**< Derivative low-pass time constant [s] (> 0 overrides alpha). */
    float integral_zone_c; /**< Integral active band [C] (> 0 limits integration). */
} PID_Controller_t;

/** @brief Initialize controller state and defaults. */
void pid_controller_init(PID_Controller_t *pid);

/** @brief Set PID gains (non-negative, finite). */
void pid_controller_set_gains(PID_Controller_t *pid, float kp, float ki, float kd);

/** @brief Read PID gains (any output pointer may be NULL). */
void pid_controller_get_gains(const PID_Controller_t *pid, float *kp, float *ki, float *kd);

/** @brief Set output saturation limits [%]. */
void pid_controller_set_limits(PID_Controller_t *pid, float min_out, float max_out);

/** @brief Reset integral, derivative, and initialization state. */
void pid_controller_reset(PID_Controller_t *pid);

/** @brief Compute PID output using pid->dt as the sampling period. */
float pid_controller_compute(PID_Controller_t *pid, float setpoint, float measured);

/** @brief Compute PID output using an explicit elapsed period dt [s]. */
float pid_controller_compute_dt(PID_Controller_t *pid, float setpoint, float measured, float dt);

/** @brief Compute individual P, I, and D terms (any output pointer may be NULL). */
void pid_controller_get_components(const PID_Controller_t *pid,
                                   float error,
                                   float *p_out,
                                   float *i_out,
                                   float *d_out);

#endif /* PID_CONTROLLER_H */
