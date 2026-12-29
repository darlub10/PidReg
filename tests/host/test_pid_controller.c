/**
 * @file test_pid_controller.c
 * @brief Host-based unit tests for main/domain/pid_controller.c (Unity framework).
 *
 * Unity core is vendored in tests/unity/ (see tests/README.md). Build
 * and run from the repository root; exact gcc/clang commands are in
 * README.md in this folder. Exit code is non-zero if any check fails.
 *
 * Covered behaviour:
 * - defaults after pid_controller_init()
 * - first call is P-only and clamped
 * - proportional action
 * - integral accumulation over ticks (Ki > 0)
 * - anti-windup (conditional integration): while saturated with the
 *   error pushing further into saturation, the integral / I-term
 *   (via pid_controller_get_components) does not keep growing, and an
 *   integral built up before saturation freezes at its level
 * - derivative on measurement: a setpoint step with constant measured
 *   value gives D = 0; a rising measured value gives D < 0 for Kd > 0
 * - invalid gains (negative, > 1000, NaN, infinity) are ignored as a
 *   whole update; boundary values 0 and 1000 are accepted
 * - pid_controller_reset() clears integral/derivative state
 * - invalid dt (<= 0) returns 0.0f
 */

#include "pid_controller.h"
#include "unity.h"

#include <math.h>

void setUp(void)
{
}

void tearDown(void)
{
}

/* ------------------------------------------------------------------ */
/* Defaults after init                                                */
/* ------------------------------------------------------------------ */
static void test_defaults_after_init(void)
{
    PID_Controller_t pid;
    pid_controller_init(&pid);

    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 10.0f, pid.Kp);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, pid.Ki);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, pid.Kd);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.1f, pid.dt);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, pid.outMin);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 100.0f, pid.outMax);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.1f, pid.alpha);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, pid.integral);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, pid.prevError);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, pid.prevMeasurement);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, pid.prevDeriv);
    TEST_ASSERT_FALSE(pid.initialized);
}

/* ------------------------------------------------------------------ */
/* First call: P-only, clamped                                        */
/* ------------------------------------------------------------------ */
static void test_first_call_p_only_clamped(void)
{
    PID_Controller_t pid;
    float p_term = 0.0f;
    float i_term = 0.0f;
    float d_term = 0.0f;
    float output = 0.0f;

    /* Unclamped case: first call is exactly P, even with Ki/Kd set. */
    pid_controller_init(&pid);
    pid_controller_set_gains(&pid, 2.0f, 5.0f, 3.0f);
    output = pid_controller_compute(&pid, 15.0f, 10.0f); /* error = 5 */
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 10.0f, output);
    TEST_ASSERT_TRUE(pid.initialized);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 5.0f, pid.prevError);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 10.0f, pid.prevMeasurement);
    pid_controller_get_components(&pid, 5.0f, &p_term, &i_term, &d_term);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 10.0f, p_term);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, i_term); /* P-only */
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, d_term); /* P-only */

    /* Clamped case: huge error saturates at outMax on the first call. */
    pid_controller_init(&pid);
    pid_controller_set_gains(&pid, 10.0f, 5.0f, 3.0f);
    output = pid_controller_compute(&pid, 100.0f, 0.0f); /* error = 100 */
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 100.0f, output);
}

/* ------------------------------------------------------------------ */
/* Proportional action                                                */
/* ------------------------------------------------------------------ */
static void test_p_action(void)
{
    PID_Controller_t pid;
    pid_controller_init(&pid);
    pid_controller_set_gains(&pid, 2.0f, 0.0f, 0.0f);

    /* First call (P-only): error 10 -> 20. */
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 20.0f, pid_controller_compute(&pid, 20.0f, 10.0f));
    /* Second call (measured changed, Kd = 0): error 5 -> 10. */
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 10.0f, pid_controller_compute(&pid, 20.0f, 15.0f));
}

/* ------------------------------------------------------------------ */
/* Integral accumulation                                              */
/* ------------------------------------------------------------------ */
static void test_integral_accumulates(void)
{
    PID_Controller_t pid;
    float p_term = 0.0f;
    float i_term = 0.0f;
    float d_term = 0.0f;
    float output = 0.0f;

    pid_controller_init(&pid);
    pid_controller_set_gains(&pid, 1.0f, 2.0f, 0.0f); /* dt = 0.1, limits 0..100 */

    /* First call (P-only): error 10 -> P = 10, integral stays 0. */
    output = pid_controller_compute(&pid, 30.0f, 20.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 10.0f, output);

    /* Tick 2: integral = 10*0.1 = 1 -> I = 2*1 = 2, output = 10 + 2. */
    output = pid_controller_compute(&pid, 30.0f, 20.0f);
    pid_controller_get_components(&pid, 10.0f, &p_term, &i_term, &d_term);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 2.0f, i_term);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 12.0f, output);

    /* Tick 3: integral = 2 -> I = 4, output = 10 + 4. */
    output = pid_controller_compute(&pid, 30.0f, 20.0f);
    pid_controller_get_components(&pid, 10.0f, &p_term, &i_term, &d_term);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 4.0f, i_term);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 14.0f, output);
}

/* ------------------------------------------------------------------ */
/* Anti-windup: conditional integration                               */
/* ------------------------------------------------------------------ */
static void test_anti_windup_conditional_integration(void)
{
    PID_Controller_t pid;
    float p_term = 0.0f;
    float i_term_a = 0.0f;
    float i_term_b = 0.0f;
    float d_term = 0.0f;
    float output = 0.0f;
    int tick = 0;

    /* Huge persistent positive error: P alone saturates the output, so
     * every tentative integration would push further into saturation
     * and must be discarded. Output stays at outMax and the I term
     * (via get_components) must not grow while saturated. */
    pid_controller_init(&pid);
    pid_controller_set_gains(&pid, 10.0f, 1.0f, 0.0f); /* limits 0..100 */

    output = pid_controller_compute(&pid, 1000.0f, 0.0f); /* first call */
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 100.0f, output);

    for (tick = 0; tick < 3; tick++)
    {
        output = pid_controller_compute(&pid, 1000.0f, 0.0f);
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 100.0f, output);
    pid_controller_get_components(&pid, 1000.0f, &p_term, &i_term_a, &d_term);

    for (tick = 0; tick < 5; tick++)
    {
        output = pid_controller_compute(&pid, 1000.0f, 0.0f);
    }
    pid_controller_get_components(&pid, 1000.0f, &p_term, &i_term_b, &d_term);

    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 100.0f, output);
    /* No integral accumulated while saturated (I == 0). */
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, i_term_a);
    /* I term stable while saturated (not growing). */
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, i_term_a, i_term_b);

    /* Integral that legitimately grew before saturation freezes at its
     * saturated level instead of winding up further: Kp = 0, Ki = 10,
     * error = 10, dt = 0.1 -> each accepted tick adds 10 to I until
     * I reaches outMax = 100; subsequent ticks must not increase it. */
    pid_controller_init(&pid);
    pid_controller_set_gains(&pid, 0.0f, 10.0f, 0.0f);
    (void)pid_controller_compute(&pid, 20.0f, 10.0f); /* first call, P = 0 */
    for (tick = 0; tick < 15; tick++)
    {
        output = pid_controller_compute(&pid, 20.0f, 10.0f);
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 100.0f, output);
    pid_controller_get_components(&pid, 10.0f, &p_term, &i_term_a, &d_term);

    for (tick = 0; tick < 5; tick++)
    {
        output = pid_controller_compute(&pid, 20.0f, 10.0f);
    }
    pid_controller_get_components(&pid, 10.0f, &p_term, &i_term_b, &d_term);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 100.0f, output);
    /* I term reached outMax before freezing. */
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 100.0f, i_term_a);
    /* I term does not grow while saturated. */
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, i_term_a, i_term_b);
}

/* ------------------------------------------------------------------ */
/* Derivative on measurement                                          */
/* ------------------------------------------------------------------ */
static void test_derivative_on_measurement(void)
{
    PID_Controller_t pid;
    float p_term = 0.0f;
    float i_term = 0.0f;
    float d_term = 0.0f;

    /* Setpoint STEP with constant measured value -> D must be 0
     * (derivative on error would kick here). */
    pid_controller_init(&pid);
    pid_controller_set_gains(&pid, 1.0f, 0.0f, 2.0f);
    (void)pid_controller_compute(&pid, 20.0f, 20.0f); /* first call */
    (void)pid_controller_compute(&pid, 30.0f, 20.0f); /* setpoint +10, measured fixed */
    pid_controller_get_components(&pid, 10.0f, &p_term, &i_term, &d_term);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, d_term);
    (void)pid_controller_compute(&pid, 45.0f, 20.0f); /* setpoint +15 again */
    pid_controller_get_components(&pid, 25.0f, &p_term, &i_term, &d_term);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, d_term);

    /* Measured value RISING toward the setpoint -> D < 0 for Kd > 0
     * (deriv_raw = -(measured - prevMeasurement)/dt is negative). */
    pid_controller_init(&pid);
    pid_controller_set_gains(&pid, 1.0f, 0.0f, 2.0f);
    (void)pid_controller_compute(&pid, 30.0f, 20.0f); /* first call */
    (void)pid_controller_compute(&pid, 30.0f, 25.0f); /* measured +5 */
    pid_controller_get_components(&pid, 5.0f, &p_term, &i_term, &d_term);
    TEST_ASSERT_TRUE(d_term < 0.0f);
    /* filt = alpha*0 + (1-alpha)*(-(25-20)/0.1) = 0.9 * -50 = -45;
     * D = Kd * filt = 2 * -45 = -90. */
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -90.0f, d_term);

    (void)pid_controller_compute(&pid, 30.0f, 30.0f); /* measured +5 again */
    pid_controller_get_components(&pid, 0.0f, &p_term, &i_term, &d_term);
    TEST_ASSERT_TRUE(d_term < 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 30.0f, pid.prevMeasurement);
}

/* ------------------------------------------------------------------ */
/* Invalid gains are ignored (whole update)                           */
/* ------------------------------------------------------------------ */
static void test_invalid_gains_ignored(void)
{
    PID_Controller_t pid;
    float kp = 0.0f;
    float ki = 0.0f;
    float kd = 0.0f;

    pid_controller_init(&pid);
    pid_controller_set_gains(&pid, 5.0f, 1.0f, 0.5f);
    pid_controller_get_gains(&pid, &kp, &ki, &kd);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 5.0f, kp);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, ki);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, kd);

    pid_controller_set_gains(&pid, -1.0f, 1.0f, 1.0f); /* negative Kp */
    pid_controller_get_gains(&pid, &kp, &ki, &kd);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 5.0f, kp);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, ki);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, kd);

    pid_controller_set_gains(&pid, 5.0f, 1001.0f, 1.0f); /* Ki > 1000 */
    pid_controller_get_gains(&pid, &kp, &ki, &kd);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 5.0f, kp);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, ki);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, kd);

    pid_controller_set_gains(&pid, 5.0f, 1.0f, NAN); /* NaN Kd */
    pid_controller_get_gains(&pid, &kp, &ki, &kd);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 5.0f, kp);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, ki);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, kd);

    pid_controller_set_gains(&pid, INFINITY, 1.0f, 1.0f); /* infinite Kp */
    pid_controller_get_gains(&pid, &kp, &ki, &kd);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 5.0f, kp);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, ki);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, kd);

    /* Boundary values 0 and 1000 are inside the valid range. */
    pid_controller_set_gains(&pid, 0.0f, 1000.0f, 0.0f);
    pid_controller_get_gains(&pid, &kp, &ki, &kd);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, kp);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1000.0f, ki);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, kd);
}

/* ------------------------------------------------------------------ */
/* Reset clears integral/derivative state                             */
/* ------------------------------------------------------------------ */
static void test_reset_clears_state(void)
{
    PID_Controller_t pid;
    float p_term = 0.0f;
    float i_term = 0.0f;
    float d_term = 0.0f;
    float output = 0.0f;

    pid_controller_init(&pid);
    pid_controller_set_gains(&pid, 2.0f, 3.0f, 4.0f);

    (void)pid_controller_compute(&pid, 20.0f, 10.0f); /* first call */
    /* Measured rises by 2 -> non-zero filtered derivative;
     * positive error integrates -> non-zero integral. */
    (void)pid_controller_compute(&pid, 20.0f, 12.0f);
    pid_controller_get_components(&pid, 8.0f, &p_term, &i_term, &d_term);
    TEST_ASSERT_TRUE(fabsf(i_term) > 1e-6f);
    TEST_ASSERT_TRUE(fabsf(d_term) > 1e-6f);

    pid_controller_reset(&pid);

    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, pid.integral);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, pid.prevError);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, pid.prevMeasurement);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, pid.prevDeriv);
    TEST_ASSERT_FALSE(pid.initialized);

    pid_controller_get_components(&pid, 8.0f, &p_term, &i_term, &d_term);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, i_term);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, d_term);

    /* Next compute takes the first-call P-only path again. */
    output = pid_controller_compute(&pid, 20.0f, 12.0f); /* error 8 */
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 16.0f, output);
}

/* ------------------------------------------------------------------ */
/* Invalid dt returns 0                                               */
/* ------------------------------------------------------------------ */
static void test_invalid_dt_returns_zero(void)
{
    PID_Controller_t pid;
    pid_controller_init(&pid);
    pid.dt = 0.0f;
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, pid_controller_compute(&pid, 20.0f, 10.0f));
    pid.dt = -0.1f;
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, pid_controller_compute(&pid, 20.0f, 10.0f));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_defaults_after_init);
    RUN_TEST(test_first_call_p_only_clamped);
    RUN_TEST(test_p_action);
    RUN_TEST(test_integral_accumulates);
    RUN_TEST(test_anti_windup_conditional_integration);
    RUN_TEST(test_derivative_on_measurement);
    RUN_TEST(test_invalid_gains_ignored);
    RUN_TEST(test_reset_clears_state);
    RUN_TEST(test_invalid_dt_returns_zero);
    return UNITY_END();
}
