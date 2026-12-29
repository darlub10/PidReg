/**
 * @file test_config_store_legacy.c
 * @brief Host tests for main/app/config_store.c - empty-store defaults,
 * validation rejection, boundary acceptance and blob persistence.
 */

#include "config_store.h"
#include "fake_nvm_param.h"
#include "unity.h"

#include <math.h>
#include <string.h>

void setUp(void)
{
}

void tearDown(void)
{
}

static void test_init_defaults_when_store_empty(void)
{
    fake_nvm_reset();
    TEST_ASSERT_EQUAL(ESP_OK, config_store_init());
    TEST_ASSERT_TRUE(config_store_is_loaded());

    TEST_ASSERT_EQUAL_UINT8(1, config_store_get_mode());
    TEST_ASSERT_EQUAL_INT(25, config_store_get_point_temp());
    TEST_ASSERT_EQUAL_INT(60, config_store_get_point_time());

    float kp = 0.0f, ki = 0.0f, kd = 0.0f;
    config_store_get_pid(&kp, &ki, &kd);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 10.0f, kp);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, ki);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, kd);

    TEST_ASSERT_EQUAL_UINT32(CFG_PWM_CYCLE_DEFAULT_SEC, config_store_get_pwm_cycle());
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, CFG_MAX_TEMP_DEFAULT_C, config_store_get_max_temp_c());
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, CFG_INTEGRAL_ZONE_DEFAULT_C, config_store_get_integral_zone_c());
    TEST_ASSERT_FALSE(config_store_get_soak_wait());

    regulation_point_t points[MAX_POINTS];
    config_store_get_points(points);
    for (uint8_t i = 0; i < MAX_POINTS; i++)
    {
        TEST_ASSERT_EQUAL_UINT8(0, points[i].enabled);
        TEST_ASSERT_EQUAL_INT16(20, points[i].start_temp_c);
        TEST_ASSERT_EQUAL_INT16(20, points[i].end_temp_c);
    }
}

static void test_validate_point_params_boundaries(void)
{
    TEST_ASSERT_TRUE(config_store_validate_point_params(CFG_TEMP_MIN_C, 0));
    TEST_ASSERT_TRUE(config_store_validate_point_params(CFG_TEMP_MAX_C, CFG_POINT_TIME_MAX_MIN));
    TEST_ASSERT_FALSE(config_store_validate_point_params(CFG_TEMP_MIN_C - 1, 0));
    TEST_ASSERT_FALSE(config_store_validate_point_params(CFG_TEMP_MAX_C + 1, 0));
    TEST_ASSERT_FALSE(config_store_validate_point_params(25, -1));
    TEST_ASSERT_FALSE(config_store_validate_point_params(25, CFG_POINT_TIME_MAX_MIN + 1));
}

static void test_setters_reject_invalid_and_keep_values(void)
{
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, config_store_set_pid(-1.0f, 0.0f, 0.0f, false));
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, config_store_set_pid(0.0f, 1001.0f, 0.0f, false));
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, config_store_set_pid(0.0f, 0.0f, NAN, false));
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, config_store_set_pid(INFINITY, 0.0f, 0.0f, false));

    float kp = 0.0f, ki = 0.0f, kd = 0.0f;
    config_store_get_pid(&kp, &ki, &kd);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 10.0f, kp);

    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, config_store_set_pwm_cycle(1, false));
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, config_store_set_pwm_cycle(3601, false));
    TEST_ASSERT_EQUAL_UINT32(10, config_store_get_pwm_cycle());

    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, config_store_set_max_temp_c(10.0f, false));
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, config_store_set_max_temp_c(NAN, false));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 150.0f, config_store_get_max_temp_c());

    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, config_store_set_integral_zone_c(-1.0f, false));
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, config_store_set_integral_zone_c(250.0f, false));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 15.0f, config_store_get_integral_zone_c());

    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, config_store_set_mode(2, false));
    TEST_ASSERT_EQUAL_UINT8(1, config_store_get_mode());

    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, config_store_set_point_params(1001, 60, false));
    TEST_ASSERT_EQUAL_INT(25, config_store_get_point_temp());
}

static void test_setters_accept_boundaries(void)
{
    TEST_ASSERT_EQUAL(ESP_OK, config_store_set_pid(0.0f, 1000.0f, 0.0f, false));
    TEST_ASSERT_EQUAL(ESP_OK, config_store_set_pwm_cycle(CFG_PWM_CYCLE_MIN_SEC, false));
    TEST_ASSERT_EQUAL(ESP_OK, config_store_set_pwm_cycle(CFG_PWM_CYCLE_MAX_SEC, false));
    TEST_ASSERT_EQUAL(ESP_OK, config_store_set_pwm_cycle(10, false));
    TEST_ASSERT_EQUAL(ESP_OK, config_store_set_max_temp_c(CFG_MAX_TEMP_MIN_C, false));
    TEST_ASSERT_EQUAL(ESP_OK, config_store_set_max_temp_c(CFG_MAX_TEMP_DEFAULT_C, false));
    TEST_ASSERT_EQUAL(ESP_OK, config_store_set_integral_zone_c(0.0f, false));
    TEST_ASSERT_EQUAL(ESP_OK, config_store_set_integral_zone_c(CFG_INTEGRAL_ZONE_DEFAULT_C, false));
    TEST_ASSERT_EQUAL(ESP_OK, config_store_set_mode(0, false));
    TEST_ASSERT_EQUAL(ESP_OK, config_store_set_mode(1, false));
    TEST_ASSERT_EQUAL(ESP_OK, config_store_set_pid(10.0f, 0.0f, 0.0f, false));
}

static void test_persist_false_does_not_write_blob(void)
{
    TEST_ASSERT_EQUAL_INT(0, fake_nvm_blob_save_count());
    TEST_ASSERT_FALSE(fake_nvm_blob_present());
}

static void test_persist_true_writes_blob(void)
{
    TEST_ASSERT_EQUAL(ESP_OK, config_store_set_pid(3.0f, 0.5f, 0.25f, true));
    TEST_ASSERT_TRUE(fake_nvm_blob_present());
    TEST_ASSERT_TRUE(fake_nvm_blob_save_count() >= 1);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 3.0f, fake_nvm_blob()->kp);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, fake_nvm_blob()->ki);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.25f, fake_nvm_blob()->kd);

    TEST_ASSERT_EQUAL(ESP_OK, config_store_set_mode(0, true));
    TEST_ASSERT_EQUAL_UINT8(0, fake_nvm_blob()->mode);

    TEST_ASSERT_EQUAL(ESP_OK, config_store_set_point_params(42, 77, true));
    TEST_ASSERT_EQUAL_INT32(42, fake_nvm_blob()->point_temp_c);
    TEST_ASSERT_EQUAL_INT32(77, fake_nvm_blob()->point_time_min);

    TEST_ASSERT_EQUAL(ESP_OK, config_store_set_pwm_cycle(2, true));
    TEST_ASSERT_EQUAL_UINT32(2, fake_nvm_blob()->pwm_cycle_sec);

    TEST_ASSERT_EQUAL(ESP_OK, config_store_set_max_temp_c(180.0f, true));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 180.0f, fake_nvm_blob()->max_temp_c);

    TEST_ASSERT_EQUAL(ESP_OK, config_store_set_integral_zone_c(12.5f, true));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 12.5f, fake_nvm_blob()->integral_zone_c);

    TEST_ASSERT_EQUAL(ESP_OK, config_store_set_soak_wait(true, true));
    TEST_ASSERT_EQUAL_UINT8(1, fake_nvm_blob()->soak_wait);
}

static void test_set_points_sanitised(void)
{
    regulation_point_t points[MAX_POINTS];
    memset(points, 0, sizeof(points));
    points[0].enabled = 7;
    points[0].time_min = 10;
    points[0].start_temp_c = -500;
    points[0].end_temp_c = 5000;
    points[1].enabled = 1;
    points[1].time_min = 0;

    TEST_ASSERT_EQUAL(ESP_OK, config_store_set_points(points, false));

    regulation_point_t stored[MAX_POINTS];
    config_store_get_points(stored);
    TEST_ASSERT_EQUAL_UINT8(1, stored[0].enabled);
    TEST_ASSERT_EQUAL_INT16(CFG_TEMP_MIN_C, stored[0].start_temp_c);
    TEST_ASSERT_EQUAL_INT16(CFG_TEMP_MAX_C, stored[0].end_temp_c);
    TEST_ASSERT_EQUAL_UINT8(0, stored[1].enabled);
}

static void test_save_all_writes_blob_matching_cache(void)
{
    int before = fake_nvm_blob_save_count();
    TEST_ASSERT_EQUAL(ESP_OK, config_store_save_all());
    TEST_ASSERT_EQUAL_INT(before + 1, fake_nvm_blob_save_count());

    float kp = 0.0f, ki = 0.0f, kd = 0.0f;
    config_store_get_pid(&kp, &ki, &kd);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, kp, fake_nvm_blob()->kp);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, ki, fake_nvm_blob()->ki);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, kd, fake_nvm_blob()->kd);
    TEST_ASSERT_EQUAL_UINT8(config_store_get_mode(), fake_nvm_blob()->mode);
    TEST_ASSERT_EQUAL_INT32(config_store_get_point_temp(), fake_nvm_blob()->point_temp_c);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_init_defaults_when_store_empty);
    RUN_TEST(test_validate_point_params_boundaries);
    RUN_TEST(test_setters_reject_invalid_and_keep_values);
    RUN_TEST(test_setters_accept_boundaries);
    RUN_TEST(test_persist_false_does_not_write_blob);
    RUN_TEST(test_persist_true_writes_blob);
    RUN_TEST(test_set_points_sanitised);
    RUN_TEST(test_save_all_writes_blob_matching_cache);
    return UNITY_END();
}
