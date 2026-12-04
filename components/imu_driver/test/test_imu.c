#include <math.h>
#include "unity.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "imu.h"

TEST_CASE("imu_read_data rejects NULL pointer", "[imu]")
{
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, imu_read_data(NULL));
}

TEST_CASE("imu_init and imu_read_data produce a valid finite sample", "[imu][hw]")
{
    TEST_ESP_OK(imu_init());
    vTaskDelay(pdMS_TO_TICKS(20));

    imu_measurement_t m = {0};
    TEST_ESP_OK(imu_read_data(&m));

    TEST_ASSERT_TRUE(m.is_valid);
    TEST_ASSERT_FALSE(isnan(m.roll));
    TEST_ASSERT_FALSE(isinf(m.roll));
    TEST_ASSERT_FALSE(isnan(m.pitch));
    TEST_ASSERT_FALSE(isinf(m.pitch));
    TEST_ASSERT_FALSE(isnan(m.gyro_x));
    TEST_ASSERT_FALSE(isnan(m.gyro_y));
    TEST_ASSERT_FALSE(isnan(m.gyro_z));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, m.yaw);
}

TEST_CASE("imu resting sanity check on level surface", "[imu][hw]")
{
    TEST_ESP_OK(imu_init());
    vTaskDelay(pdMS_TO_TICKS(20));

    const int samples = 10;
    float sum_roll = 0.0f, sum_pitch = 0.0f;
    float sum_gx = 0.0f, sum_gy = 0.0f, sum_gz = 0.0f;

    for (int i = 0; i < samples; i++) {
        imu_measurement_t m = {0};
        TEST_ESP_OK(imu_read_data(&m));
        TEST_ASSERT_TRUE(m.is_valid);
        sum_roll  += m.roll;
        sum_pitch += m.pitch;
        sum_gx    += m.gyro_x;
        sum_gy    += m.gyro_y;
        sum_gz    += m.gyro_z;
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    TEST_ASSERT_FLOAT_WITHIN(20.0f, 0.0f, sum_roll  / samples);
    TEST_ASSERT_FLOAT_WITHIN(20.0f, 0.0f, sum_pitch / samples);
    TEST_ASSERT_FLOAT_WITHIN(15.0f, 0.0f, sum_gx    / samples);
    TEST_ASSERT_FLOAT_WITHIN(15.0f, 0.0f, sum_gy    / samples);
    TEST_ASSERT_FLOAT_WITHIN(15.0f, 0.0f, sum_gz    / samples);
}

TEST_CASE("imu_recover resets I2C bus and restores valid reads", "[imu][hw]")
{
    TEST_ESP_OK(imu_init());
    TEST_ESP_OK(imu_recover());
    vTaskDelay(pdMS_TO_TICKS(20));

    imu_measurement_t m = {0};
    TEST_ESP_OK(imu_read_data(&m));
    TEST_ASSERT_TRUE(m.is_valid);
}
