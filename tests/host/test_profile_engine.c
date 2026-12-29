/**
 * @file test_profile_engine.c
 * @brief Host-based unit tests for main/domain/profile_engine.c (Unity).
 *
 * Covers profile sanitising, total-time accounting, piecewise-linear
 * interpolation (boundaries, disabled segments, beyond-end hold) and
 * the time-proportional PWM window math (step clamping, wrap-around).
 * Build/run commands: README.md in this folder.
 */

#include "profile_engine.h"
#include "unity.h"

#include <string.h>

void setUp(void)
{
}

void tearDown(void)
{
}

static void clear_points(regulation_point_t points[MAX_POINTS])
{
    memset(points, 0, sizeof(regulation_point_t) * MAX_POINTS);
}

static void set_point(regulation_point_t *point, uint8_t enabled, uint32_t time_min, int16_t start,
                      int16_t end)
{
    point->enabled = enabled;
    point->time_min = time_min;
    point->start_temp_c = start;
    point->end_temp_c = end;
}

/* ------------------------------------------------------------------ */
/* Sanitising                                                         */
/* ------------------------------------------------------------------ */
static void test_sanitise_normalises_and_clamps(void)
{
    regulation_point_t points[MAX_POINTS];
    clear_points(points);

    /* enabled normalised to 0/1 */
    set_point(&points[0], 7, 10, 20, 30);
    profile_sanitise_points(points);
    TEST_ASSERT_EQUAL_UINT8(1, points[0].enabled);
    TEST_ASSERT_EQUAL_UINT8(0, points[1].enabled);

    /* temps clamped to REG_TEMP_MIN_C..REG_TEMP_MAX_C */
    set_point(&points[0], 1, 10, -500, 5000);
    profile_sanitise_points(points);
    TEST_ASSERT_EQUAL_INT16(REG_TEMP_MIN_C, points[0].start_temp_c);
    TEST_ASSERT_EQUAL_INT16(REG_TEMP_MAX_C, points[0].end_temp_c);

    /* time_min clamped to REG_CURVE_TIME_MAX_MIN */
    set_point(&points[0], 1, REG_CURVE_TIME_MAX_MIN + 1000u, 20, 20);
    profile_sanitise_points(points);
    TEST_ASSERT_EQUAL_UINT32(REG_CURVE_TIME_MAX_MIN, points[0].time_min);
}

static void test_sanitise_zero_duration_disabled(void)
{
    regulation_point_t points[MAX_POINTS];
    clear_points(points);

    set_point(&points[0], 1, 0, 20, 30);
    set_point(&points[1], 0, 0, 20, 30);
    set_point(&points[2], 1, 5, 20, 30);
    profile_sanitise_points(points);

    TEST_ASSERT_EQUAL_UINT8(0, points[0].enabled); /* enabled + 0 min -> disabled */
    TEST_ASSERT_EQUAL_UINT8(0, points[1].enabled);
    TEST_ASSERT_EQUAL_UINT8(1, points[2].enabled);
}

static void test_sanitise_in_range_unchanged(void)
{
    regulation_point_t points[MAX_POINTS];
    clear_points(points);
    set_point(&points[0], 1, 60, -50, 1000);
    set_point(&points[1], 1, 9999, 1000, -50);
    profile_sanitise_points(points);

    TEST_ASSERT_EQUAL_UINT8(1, points[0].enabled);
    TEST_ASSERT_EQUAL_UINT32(60, points[0].time_min);
    TEST_ASSERT_EQUAL_INT16(-50, points[0].start_temp_c);
    TEST_ASSERT_EQUAL_INT16(1000, points[0].end_temp_c);
    TEST_ASSERT_EQUAL_UINT32(9999, points[1].time_min);
    TEST_ASSERT_EQUAL_INT16(1000, points[1].start_temp_c);
    TEST_ASSERT_EQUAL_INT16(-50, points[1].end_temp_c);
}

/* ------------------------------------------------------------------ */
/* Total time                                                         */
/* ------------------------------------------------------------------ */
static void test_total_time_counts_enabled_only(void)
{
    regulation_point_t points[MAX_POINTS];
    clear_points(points);

    TEST_ASSERT_EQUAL_UINT32(0, profile_total_time_min(points));

    set_point(&points[0], 1, 60, 20, 30);
    set_point(&points[1], 0, 600, 20, 30); /* disabled: ignored */
    set_point(&points[2], 1, 30, 20, 30);
    TEST_ASSERT_EQUAL_UINT32(90, profile_total_time_min(points));
}

/* ------------------------------------------------------------------ */
/* Interpolation                                                      */
/* ------------------------------------------------------------------ */
static void test_temp_at_no_enabled_points(void)
{
    regulation_point_t points[MAX_POINTS];
    clear_points(points);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 20.0f, profile_temp_at_sec(points, 0));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 20.0f, profile_temp_at_sec(points, 3600));
}

static void test_temp_at_single_segment(void)
{
    regulation_point_t points[MAX_POINTS];
    clear_points(points);
    set_point(&points[0], 1, 60, 20, 80); /* 60 min ramp 20 -> 80 */

    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 20.0f, profile_temp_at_sec(points, 0));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 50.0f, profile_temp_at_sec(points, 1800)); /* halfway */
    /* At/past the exact end the end temperature is held. */
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 80.0f, profile_temp_at_sec(points, 3600));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 80.0f, profile_temp_at_sec(points, 7200));
}

static void test_temp_at_segment_boundary(void)
{
    regulation_point_t points[MAX_POINTS];
    clear_points(points);
    set_point(&points[0], 1, 60, 20, 80);  /* 0..3600 s: 20 -> 80 */
    set_point(&points[1], 1, 60, 100, 40); /* 3600..7200 s: 100 -> 40 (jump at boundary) */

    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 79.9833f, profile_temp_at_sec(points, 3599));
    /* Exact boundary: next segment's start applies. */
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 100.0f, profile_temp_at_sec(points, 3600));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 70.0f, profile_temp_at_sec(points, 5400)); /* halfway down */
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 40.0f, profile_temp_at_sec(points, 7200));
}

static void test_temp_at_skips_disabled_segments(void)
{
    regulation_point_t points[MAX_POINTS];
    clear_points(points);
    set_point(&points[0], 1, 60, 20, 80);
    set_point(&points[1], 0, 600, 500, 500); /* disabled: consumes no time */
    set_point(&points[2], 1, 60, 80, 20);

    /* t=3600 is the start of segment 3 (segment 2 skipped entirely). */
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 80.0f, profile_temp_at_sec(points, 3600));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 50.0f, profile_temp_at_sec(points, 5400));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 20.0f, profile_temp_at_sec(points, 7200));
}

static void test_temp_at_zero_duration_enabled_segment(void)
{
    regulation_point_t points[MAX_POINTS];
    clear_points(points);
    /* Unsanitised input: enabled zero-duration segment must not divide
     * by zero; after sanitising it is disabled and skipped. */
    set_point(&points[0], 1, 0, 33, 44);
    set_point(&points[1], 1, 60, 20, 80);

    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 33.0f, profile_temp_at_sec(points, 0));
    profile_sanitise_points(points);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 20.0f, profile_temp_at_sec(points, 0));
}

/* ------------------------------------------------------------------ */
/* PWM duty clamping                                                  */
/* ------------------------------------------------------------------ */
static void test_pwm_clamp_duty_edges(void)
{
    TEST_ASSERT_EQUAL_UINT8(0, pwm_clamp_duty(0, 5));     /* off stays off */
    TEST_ASSERT_EQUAL_UINT8(5, pwm_clamp_duty(1, 5));     /* raised to step */
    TEST_ASSERT_EQUAL_UINT8(5, pwm_clamp_duty(5, 5));
    TEST_ASSERT_EQUAL_UINT8(6, pwm_clamp_duty(6, 5));     /* middle passes through */
    TEST_ASSERT_EQUAL_UINT8(94, pwm_clamp_duty(94, 5));
    TEST_ASSERT_EQUAL_UINT8(100, pwm_clamp_duty(95, 5));  /* saturated to 100 */
    TEST_ASSERT_EQUAL_UINT8(100, pwm_clamp_duty(99, 5));
    TEST_ASSERT_EQUAL_UINT8(100, pwm_clamp_duty(100, 5));
}

static void test_pwm_clamp_duty_step_fallback_and_large_step(void)
{
    /* step == 0 falls back to 5 (matches temp_reg's historical guard). */
    TEST_ASSERT_EQUAL_UINT8(5, pwm_clamp_duty(3, 0));
    TEST_ASSERT_EQUAL_UINT8(50, pwm_clamp_duty(30, 50));
    TEST_ASSERT_EQUAL_UINT8(100, pwm_clamp_duty(60, 50));
    TEST_ASSERT_EQUAL_UINT8(0, pwm_clamp_duty(0, 0));
}

/* ------------------------------------------------------------------ */
/* PWM window / elapsed                                                 */
/* ------------------------------------------------------------------ */
static void test_pwm_elapsed_and_wrap(void)
{
    TEST_ASSERT_EQUAL_UINT32(0, pwm_elapsed_ms(1000, 1000));
    TEST_ASSERT_EQUAL_UINT32(250, pwm_elapsed_ms(1250, 1000));
    /* Wrap across the 32-bit ms boundary: start 1000 ms before wrap,
     * now 1000 ms after -> 2000 ms elapsed. */
    TEST_ASSERT_EQUAL_UINT32(2000, pwm_elapsed_ms(1000, 0xFFFFFC18u));
}

static void test_pwm_relay_active_window(void)
{
    const uint32_t cycle_ms = 10000; /* 10 s cycle, 30% duty -> 3 s active */

    TEST_ASSERT_TRUE(pwm_relay_active_for_duty(30, cycle_ms, 0));
    TEST_ASSERT_TRUE(pwm_relay_active_for_duty(30, cycle_ms, 2999));
    TEST_ASSERT_FALSE(pwm_relay_active_for_duty(30, cycle_ms, 3000));
    TEST_ASSERT_FALSE(pwm_relay_active_for_duty(30, cycle_ms, 9999));

    TEST_ASSERT_FALSE(pwm_relay_active_for_duty(0, cycle_ms, 0));
    TEST_ASSERT_TRUE(pwm_relay_active_for_duty(100, cycle_ms, 9999));
    TEST_ASSERT_FALSE(pwm_relay_active_for_duty(50, 0, 0)); /* zero cycle never active */
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_sanitise_normalises_and_clamps);
    RUN_TEST(test_sanitise_zero_duration_disabled);
    RUN_TEST(test_sanitise_in_range_unchanged);
    RUN_TEST(test_total_time_counts_enabled_only);
    RUN_TEST(test_temp_at_no_enabled_points);
    RUN_TEST(test_temp_at_single_segment);
    RUN_TEST(test_temp_at_segment_boundary);
    RUN_TEST(test_temp_at_skips_disabled_segments);
    RUN_TEST(test_temp_at_zero_duration_enabled_segment);
    RUN_TEST(test_pwm_clamp_duty_edges);
    RUN_TEST(test_pwm_clamp_duty_step_fallback_and_large_step);
    RUN_TEST(test_pwm_elapsed_and_wrap);
    RUN_TEST(test_pwm_relay_active_window);
    return UNITY_END();
}
