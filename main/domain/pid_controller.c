/**
 * @file pid_controller.c
 * @brief PID Controller implementation
 *
 * Pure C: depends only on pid_controller.h (<stdint.h>/<stdbool.h>)
 * and <math.h>, so this file compiles unchanged on a host machine.
 */

#include "pid_controller.h"
#include <math.h>

#define PID_CHECK(p)                                                                               \
    if (!(p))                                                                                      \
    return

/** @brief A gain is valid only when finite and within 0..PID_GAIN_MAX. */
#define PID_GAIN_MAX 1000.0f

static bool pid_gain_is_valid(float gain)
{
    return isfinite(gain) && (gain >= 0.0f) && (gain <= PID_GAIN_MAX);
}

void pid_controller_init(PID_Controller_t *pid)
{
    PID_CHECK(pid);
    pid->Kp = 10.0f;
    pid->Ki = 0.0f;
    pid->Kd = 0.0f;
    pid->dt = 0.1f;
    pid->integral = 0.0f;
    pid->prevError = 0.0f;
    pid->prevMeasurement = 0.0f;
    pid->prevDeriv = 0.0f;
    pid->outMin = 0.0f;
    pid->outMax = 100.0f;
    pid->alpha = 0.1f;
    pid->initialized = false;
    pid->deriv_tau_s = 0.0f;
    pid->integral_zone_c = 0.0f;
}

void pid_controller_set_gains(PID_Controller_t *pid, float kp, float ki, float kd)
{
    PID_CHECK(pid);
    if (!pid_gain_is_valid(kp) || !pid_gain_is_valid(ki) || !pid_gain_is_valid(kd))
    {
        return;
    }
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
}

void pid_controller_get_gains(const PID_Controller_t *pid, float *kp, float *ki, float *kd)
{
    PID_CHECK(pid);
    if (kp)
    {
        *kp = pid->Kp;
    }
    if (ki)
    {
        *ki = pid->Ki;
    }
    if (kd)
    {
        *kd = pid->Kd;
    }
}

void pid_controller_set_limits(PID_Controller_t *pid, float min_out, float max_out)
{
    PID_CHECK(pid);
    pid->outMin = min_out;
    pid->outMax = max_out;
    if (pid->outMin > pid->outMax)
    {
        float temp = pid->outMin;
        pid->outMin = pid->outMax;
        pid->outMax = temp;
    }
}

void pid_controller_reset(PID_Controller_t *pid)
{
    PID_CHECK(pid);
    pid->integral = 0.0f;
    pid->prevError = 0.0f;
    pid->prevMeasurement = 0.0f;
    pid->prevDeriv = 0.0f;
    pid->initialized = false;
}

float pid_controller_compute_dt(PID_Controller_t *pid, float setpoint, float measured, float dt)
{
    if (!pid)
    {
        return 0.0f;
    }

    if (!isfinite(dt) || dt <= 0.0f || !isfinite(setpoint) || !isfinite(measured))
    {
        return 0.0f;
    }

    float error = setpoint - measured;

    /* ---- First-call initialization ---- */
    if (!pid->initialized)
    {
        pid->prevError = error;
        pid->prevMeasurement = measured;
        pid->prevDeriv = 0.0f;
        pid->integral = 0.0f;
        pid->initialized = true;
        float output = pid->Kp * error;
        if (output > pid->outMax)
        {
            output = pid->outMax;
        }
        if (output < pid->outMin)
        {
            output = pid->outMin;
        }
        return output;
    }

    /* ---- Proportional term ---- */
    float P = pid->Kp * error;

    /* ---- Derivative term: on measurement, with low-pass filtering ---- */
    float D = 0.0f;
    if (pid->Kd > 0.0f)
    {
        float alpha_eff = pid->alpha;
        if (pid->deriv_tau_s > 0.0f)
        {
            alpha_eff = pid->deriv_tau_s / (pid->deriv_tau_s + dt);
        }
        if (alpha_eff < 0.0f)
        {
            alpha_eff = 0.0f;
        }
        else if (alpha_eff > 1.0f)
        {
            alpha_eff = 1.0f;
        }
        float deriv_raw = -(measured - pid->prevMeasurement) / dt;
        float deriv_filt = alpha_eff * pid->prevDeriv + (1.0f - alpha_eff) * deriv_raw;
        pid->prevDeriv = deriv_filt;
        D = pid->Kd * deriv_filt;
    }

    /* ---- Integral term with optional active zone + conditional anti-windup ---- */
    float candidateIntegral = pid->integral;
    if (pid->Ki > 0.0f)
    {
        bool in_zone = (pid->integral_zone_c <= 0.0f) || (fabsf(error) <= pid->integral_zone_c);
        if (in_zone)
        {
            candidateIntegral = pid->integral + error * dt;
        }
    }
    else
    {
        pid->integral = 0.0f;
        candidateIntegral = 0.0f;
    }

    float output = P + pid->Ki * candidateIntegral + D;

    if (((output > pid->outMax) && (error > 0.0f)) || ((output < pid->outMin) && (error < 0.0f)))
    {
        candidateIntegral = pid->integral;
        output = P + pid->Ki * candidateIntegral + D;
    }
    pid->integral = candidateIntegral;

    /* ---- Output clamp ---- */
    if (output > pid->outMax)
    {
        output = pid->outMax;
    }
    else if (output < pid->outMin)
    {
        output = pid->outMin;
    }

    pid->prevError = error;
    pid->prevMeasurement = measured;

    return output;
}

float pid_controller_compute(PID_Controller_t *pid, float setpoint, float measured)
{
    if (!pid)
    {
        return 0.0f;
    }
    return pid_controller_compute_dt(pid, setpoint, measured, pid->dt);
}

void pid_controller_get_components(const PID_Controller_t *pid,
                                   float error,
                                   float *p_out,
                                   float *i_out,
                                   float *d_out)
{
    PID_CHECK(pid);
    if (p_out)
    {
        *p_out = pid->Kp * error;
    }
    if (i_out)
    {
        *i_out = (pid->Ki > 0.0f) ? (pid->Ki * pid->integral) : 0.0f;
    }
    if (d_out)
    {
        *d_out = (pid->Kd > 0.0f) ? (pid->Kd * pid->prevDeriv) : 0.0f;
    }
}
