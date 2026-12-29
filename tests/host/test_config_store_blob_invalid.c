/**
 * @file test_config_store_blob_invalid.c
 * @brief Host tests: an invalid blob (NaN gain) falls back to legacy values.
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

static void test_invalid_blob_falls_back_to_legacy(void)
{
    fake_nvm_reset();

    regulation_point_t legacy_points[MAX_POINTS];
    memset(legacy_points, 0, sizeof(legacy_points));
    legacy_points[0].enabled = 1;
    legacy_points[0].time_min = 15;
    legacy_points[0].start_temp_c = 10;
    legacy_points[0].end_temp_c = 20;
    fake_nvm_set_legacy_points(legacy_points);
    fake_nvm_set_legacy_point_params(33, 44);
    fake_nvm_set_legacy_mode(0);
    fake_nvm_set_legacy_pid(4.0f, 5.0f, 6.0f);
    fake_nvm_set_legacy_pwm(30, 7);

    nvm_config_blob_t blob;
    memset(&blob, 0, sizeof(blob));
    blob.points[0].enabled = 1;
    blob.points[0].time_min = 45;
    blob.points[0].start_temp_c = 100;
    blob.points[0].end_temp_c = 200;
    blob.point_temp_c = 55;
    blob.point_time_min = 66;
    blob.mode = 1;
    blob.kp = NAN;
    blob.ki = 8.0f;
    blob.kd = 9.0f;
    blob.pwm_cycle_sec = 20;
    blob.max_temp_c = 150.0f;
    blob.integral_zone_c = 15.0f;
    fake_nvm_set_blob(&blob);

    TEST_ASSERT_EQUAL(ESP_OK, config_store_init());

    float kp = 0.0f, ki = 0.0f, kd = 0.0f;
    config_store_get_pid(&kp, &ki, &kd);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 4.0f, kp);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 5.0f, ki);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 6.0f, kd);

    TEST_ASSERT_EQUAL_UINT8(0, config_store_get_mode());
    TEST_ASSERT_EQUAL_INT(33, config_store_get_point_temp());
    TEST_ASSERT_EQUAL_INT(44, config_store_get_point_time());
    TEST_ASSERT_EQUAL_UINT32(30, config_store_get_pwm_cycle());
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 150.0f, config_store_get_max_temp_c());
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 15.0f, config_store_get_integral_zone_c());

    regulation_point_t points[MAX_POINTS];
    config_store_get_points(points);
    TEST_ASSERT_EQUAL_UINT32(15, points[0].time_min);
    TEST_ASSERT_EQUAL_INT16(10, points[0].start_temp_c);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_invalid_blob_falls_back_to_legacy);
    return UNITY_END();
}
