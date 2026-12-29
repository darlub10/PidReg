/**
 * @file test_config_store_blob.c
 * @brief Host tests: a valid config blob wins over legacy per-key values.
 */

#include "config_store.h"
#include "fake_nvm_param.h"
#include "unity.h"

#include <string.h>

void setUp(void)
{
}

void tearDown(void)
{
}

static void test_blob_wins_over_legacy(void)
{
    fake_nvm_reset();

    regulation_point_t legacy_points[MAX_POINTS];
    memset(legacy_points, 0, sizeof(legacy_points));
    legacy_points[0].enabled = 1;
    legacy_points[0].time_min = 15;
    legacy_points[0].start_temp_c = 10;
    legacy_points[0].end_temp_c = 20;
    fake_nvm_set_legacy_points(legacy_points);
    fake_nvm_set_legacy_point_params(111, 222);
    fake_nvm_set_legacy_mode(0);
    fake_nvm_set_legacy_pid(1.0f, 2.0f, 3.0f);
    fake_nvm_set_legacy_pwm(99, 9);

    nvm_config_blob_t blob;
    memset(&blob, 0, sizeof(blob));
    blob.points[0].enabled = 1;
    blob.points[0].time_min = 45;
    blob.points[0].start_temp_c = 100;
    blob.points[0].end_temp_c = 200;
    blob.points[1].enabled = 1;
    blob.points[1].time_min = 0;
    blob.points[1].start_temp_c = 10;
    blob.points[1].end_temp_c = 20;
    blob.points[2].enabled = 0;
    blob.points[2].time_min = 30;
    blob.points[2].start_temp_c = 9999;
    blob.points[2].end_temp_c = -9999;
    blob.point_temp_c = 55;
    blob.point_time_min = 66;
    blob.mode = 1;
    blob.kp = 7.0f;
    blob.ki = 8.0f;
    blob.kd = 9.0f;
    blob.pwm_cycle_sec = 2;
    blob.max_temp_c = 165.0f;
    blob.integral_zone_c = 12.0f;
    blob.soak_wait = 1;
    fake_nvm_set_blob(&blob);

    TEST_ASSERT_EQUAL(ESP_OK, config_store_init());

    TEST_ASSERT_EQUAL_UINT8(1, config_store_get_mode());
    TEST_ASSERT_EQUAL_INT(55, config_store_get_point_temp());
    TEST_ASSERT_EQUAL_INT(66, config_store_get_point_time());

    float kp = 0.0f, ki = 0.0f, kd = 0.0f;
    config_store_get_pid(&kp, &ki, &kd);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 7.0f, kp);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 8.0f, ki);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 9.0f, kd);

    TEST_ASSERT_EQUAL_UINT32(2, config_store_get_pwm_cycle());
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 165.0f, config_store_get_max_temp_c());
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 12.0f, config_store_get_integral_zone_c());
    TEST_ASSERT_TRUE(config_store_get_soak_wait());

    regulation_point_t points[MAX_POINTS];
    config_store_get_points(points);
    TEST_ASSERT_EQUAL_UINT8(1, points[0].enabled);
    TEST_ASSERT_EQUAL_UINT32(45, points[0].time_min);
    TEST_ASSERT_EQUAL_INT16(100, points[0].start_temp_c);
    TEST_ASSERT_EQUAL_INT16(200, points[0].end_temp_c);
    TEST_ASSERT_EQUAL_UINT8(0, points[1].enabled);
    TEST_ASSERT_EQUAL_INT16(CFG_TEMP_MAX_C, points[2].start_temp_c);
    TEST_ASSERT_EQUAL_INT16(CFG_TEMP_MIN_C, points[2].end_temp_c);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_blob_wins_over_legacy);
    return UNITY_END();
}
