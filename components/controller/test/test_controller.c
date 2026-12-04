#include <math.h>
#include "unity.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/ledc.h"
#include "esp_rom_sys.h"
#include "controller.h"
#include "servo_driver.h"

#define TEST_SERVO_PWM_FREQ_HZ   50
#define TEST_SERVO_MAX_DUTY      ((1U << 14) - 1) // Matches SERVO_PWM_RES = LEDC_TIMER_14_BIT
#define TEST_SERVO_MIN_US        600
#define TEST_SERVO_MAX_US        2400
#define TEST_SERVO_NEUTRAL_US    1500
#define TEST_SERVO_MAX_ANGLE_DEG 90.0f
#define TEST_SERVO_ROLL_GPIO     40
#define TEST_SERVO_PITCH_GPIO    41

// Tolerance accounts for 14-bit LEDC quantization (~0.12 deg) + minor dt jitter
#define ANGLE_TOL_DEG            0.35f

static void init_test_servos(void)
{
    static bool s_servos_ready = false;
    if (s_servos_ready) {
        return;
    }

    servo_config_t servos[SERVO_COUNT] = {
        [SERVO_AXIS_ROLL] = {
            .gpio_num         = TEST_SERVO_ROLL_GPIO,
            .min_pulse_us     = TEST_SERVO_MIN_US,
            .max_pulse_us     = TEST_SERVO_MAX_US,
            .neutral_pulse_us = TEST_SERVO_NEUTRAL_US,
            .max_angle_deg    = TEST_SERVO_MAX_ANGLE_DEG,
            .angle_limit_deg  = 60.0f,
            .gain             = 1.0f,
            .offset_deg       = 0.0f,
            .invert           = false,
        },
        [SERVO_AXIS_PITCH] = {
            .gpio_num         = TEST_SERVO_PITCH_GPIO,
            .min_pulse_us     = TEST_SERVO_MIN_US,
            .max_pulse_us     = TEST_SERVO_MAX_US,
            .neutral_pulse_us = TEST_SERVO_NEUTRAL_US,
            .max_angle_deg    = TEST_SERVO_MAX_ANGLE_DEG,
            .angle_limit_deg  = 60.0f,
            .gain             = 1.0f,
            .offset_deg       = 0.0f,
            .invert           = false,
        },
    };
    TEST_ESP_OK(servo_driver_init(TEST_SERVO_PWM_FREQ_HZ, servos));
    s_servos_ready = true;
}

// LEDC latches duty updates at the end of each 50 Hz (20 ms) PWM period.
static void wait_for_pwm_latch(void)
{
    vTaskDelay(pdMS_TO_TICKS(30));
}

static float read_servo_cmd_deg(servo_id_t axis)
{
    ledc_channel_t ch = (ledc_channel_t)(LEDC_CHANNEL_0 + axis);
    uint32_t duty = ledc_get_duty(LEDC_LOW_SPEED_MODE, ch);
    float period_us = 1000000.0f / (float)TEST_SERVO_PWM_FREQ_HZ;
    float pulse_us = ((float)duty / (float)TEST_SERVO_MAX_DUTY) * period_us;
    float half_span_us = (float)(TEST_SERVO_MAX_US - TEST_SERVO_MIN_US) * 0.5f;
    return ((pulse_us - (float)TEST_SERVO_NEUTRAL_US) / half_span_us) * TEST_SERVO_MAX_ANGLE_DEG;
}

static imu_measurement_t make_imu(float roll, float pitch, float gx, float gy, bool valid)
{
    imu_measurement_t m = {
        .roll     = roll,
        .pitch    = pitch,
        .yaw      = 0.0f,
        .gyro_x   = gx,
        .gyro_y   = gy,
        .gyro_z   = 0.0f,
        .is_valid = valid,
    };
    return m;
}

TEST_CASE("controller seeds state and commands neutral on first valid sample", "[controller]")
{
    init_test_servos();
    controller_config_t cfg = {
        .roll  = { .kp = 1.0f, .kd = 0.0f, .filter_alpha = 0.96f },
        .pitch = { .kp = 1.0f, .kd = 0.0f, .filter_alpha = 0.96f },
    };
    TEST_ESP_OK(controller_init(&cfg));

    imu_measurement_t tilted = make_imu(25.0f, -15.0f, 0.0f, 0.0f, true);
    controller_update(&tilted, 0.0f, 0.0f);
    wait_for_pwm_latch();

    TEST_ASSERT_FLOAT_WITHIN(ANGLE_TOL_DEG, 0.0f, read_servo_cmd_deg(SERVO_AXIS_ROLL));
    TEST_ASSERT_FLOAT_WITHIN(ANGLE_TOL_DEG, 0.0f, read_servo_cmd_deg(SERVO_AXIS_PITCH));
}

TEST_CASE("controller ignores NULL and invalid IMU measurements", "[controller]")
{
    init_test_servos();
    controller_config_t cfg = {
        .roll  = { .kp = 1.0f, .kd = 0.0f, .filter_alpha = 0.0f },
        .pitch = { .kp = 1.0f, .kd = 0.0f, .filter_alpha = 0.0f },
    };
    TEST_ESP_OK(controller_init(&cfg));

    // Seed, then drive to a known non-zero angle
    imu_measurement_t m0 = make_imu(0.0f, 0.0f, 0.0f, 0.0f, true);
    controller_update(&m0, 0.0f, 0.0f);
    esp_rom_delay_us(10000);

    imu_measurement_t m1 = make_imu(12.0f, -8.0f, 0.0f, 0.0f, true);
    controller_update(&m1, 0.0f, 0.0f);
    wait_for_pwm_latch();

    float roll_before = read_servo_cmd_deg(SERVO_AXIS_ROLL);
    float pitch_before = read_servo_cmd_deg(SERVO_AXIS_PITCH);

    // NULL and invalid samples must leave servo outputs untouched
    controller_update(NULL, 0.0f, 0.0f);
    imu_measurement_t invalid = make_imu(45.0f, 45.0f, 200.0f, 200.0f, false);
    controller_update(&invalid, 0.0f, 0.0f);
    wait_for_pwm_latch();

    TEST_ASSERT_FLOAT_WITHIN(0.01f, roll_before, read_servo_cmd_deg(SERVO_AXIS_ROLL));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, pitch_before, read_servo_cmd_deg(SERVO_AXIS_PITCH));
}

TEST_CASE("controller proportional response opposes tilt with complementary filter", "[controller]")
{
    init_test_servos();
    controller_config_t cfg = {
        .roll  = { .kp = 1.0f, .kd = 0.0f, .filter_alpha = 0.96f },
        .pitch = { .kp = 1.0f, .kd = 0.0f, .filter_alpha = 0.96f },
    };
    TEST_ESP_OK(controller_init(&cfg));

    imu_measurement_t flat = make_imu(0.0f, 0.0f, 0.0f, 0.0f, true);
    controller_update(&flat, 0.0f, 0.0f);
    esp_rom_delay_us(10000);

    // est = 0.96 * 0 + 0.04 * angle => cmd = -est
    imu_measurement_t step = make_imu(25.0f, -50.0f, 0.0f, 0.0f, true);
    controller_update(&step, 0.0f, 0.0f);
    wait_for_pwm_latch();

    TEST_ASSERT_FLOAT_WITHIN(ANGLE_TOL_DEG, -1.0f, read_servo_cmd_deg(SERVO_AXIS_ROLL));
    TEST_ASSERT_FLOAT_WITHIN(ANGLE_TOL_DEG,  2.0f, read_servo_cmd_deg(SERVO_AXIS_PITCH));
}

TEST_CASE("controller integrates gyro and applies derivative damping", "[controller]")
{
    init_test_servos();
    controller_config_t cfg = {
        .roll  = { .kp = 1.0f, .kd = 0.1f, .filter_alpha = 0.96f },
        .pitch = { .kp = 1.0f, .kd = 0.1f, .filter_alpha = 0.96f },
    };
    TEST_ESP_OK(controller_init(&cfg));

    imu_measurement_t flat = make_imu(0.0f, 0.0f, 0.0f, 0.0f, true);
    controller_update(&flat, 0.0f, 0.0f);
    esp_rom_delay_us(10000); // dt ~= 0.01 s

    // roll_est  = 0.96 * (0 + 100 * 0.01) =  0.96 => roll_cmd  = -0.96 - 0.1 * 100  = -10.96 deg
    // pitch_est = 0.96 * (0 -  50 * 0.01) = -0.48 => pitch_cmd =  0.48 - 0.1 * (-50) = +5.48 deg
    imu_measurement_t rate = make_imu(0.0f, 0.0f, 100.0f, -50.0f, true);
    controller_update(&rate, 0.0f, 0.0f);
    wait_for_pwm_latch();

    TEST_ASSERT_FLOAT_WITHIN(ANGLE_TOL_DEG, -10.96f, read_servo_cmd_deg(SERVO_AXIS_ROLL));
    TEST_ASSERT_FLOAT_WITHIN(ANGLE_TOL_DEG,   5.48f, read_servo_cmd_deg(SERVO_AXIS_PITCH));
}

TEST_CASE("controller clamps large dt (> 0.1s) to 0.01s", "[controller]")
{
    init_test_servos();
    controller_config_t cfg = {
        .roll  = { .kp = 1.0f, .kd = 0.0f, .filter_alpha = 1.0f },
        .pitch = { .kp = 1.0f, .kd = 0.0f, .filter_alpha = 1.0f },
    };
    TEST_ESP_OK(controller_init(&cfg));

    imu_measurement_t flat = make_imu(0.0f, 0.0f, 0.0f, 0.0f, true);
    controller_update(&flat, 0.0f, 0.0f);
    esp_rom_delay_us(120000); // 120 ms > 100 ms limit => should clamp dt to 0.01 s

    // With clamped dt = 0.01 s: est = 100 * 0.01 = 1.0 deg (not 12.0 deg)
    imu_measurement_t rate = make_imu(0.0f, 0.0f, 100.0f, 0.0f, true);
    controller_update(&rate, 0.0f, 0.0f);
    wait_for_pwm_latch();

    TEST_ASSERT_FLOAT_WITHIN(ANGLE_TOL_DEG, -1.0f, read_servo_cmd_deg(SERVO_AXIS_ROLL));
}

TEST_CASE("controller_reset re-seeds and returns servos to neutral", "[controller]")
{
    init_test_servos();
    controller_config_t cfg = {
        .roll  = { .kp = 1.0f, .kd = 0.0f, .filter_alpha = 0.0f },
        .pitch = { .kp = 1.0f, .kd = 0.0f, .filter_alpha = 0.0f },
    };
    TEST_ESP_OK(controller_init(&cfg));

    imu_measurement_t m0 = make_imu(0.0f, 0.0f, 0.0f, 0.0f, true);
    controller_update(&m0, 0.0f, 0.0f);
    esp_rom_delay_us(10000);

    imu_measurement_t tilted = make_imu(15.0f, -15.0f, 0.0f, 0.0f, true);
    controller_update(&tilted, 0.0f, 0.0f);
    wait_for_pwm_latch();
    TEST_ASSERT_FLOAT_WITHIN(ANGLE_TOL_DEG, -15.0f, read_servo_cmd_deg(SERVO_AXIS_ROLL));

    controller_reset();
    controller_update(&tilted, 0.0f, 0.0f);
    wait_for_pwm_latch();
    TEST_ASSERT_FLOAT_WITHIN(ANGLE_TOL_DEG, 0.0f, read_servo_cmd_deg(SERVO_AXIS_ROLL));
    TEST_ASSERT_FLOAT_WITHIN(ANGLE_TOL_DEG, 0.0f, read_servo_cmd_deg(SERVO_AXIS_PITCH));
}
