#include "controller.h"
#include "servo_driver.h"
#include "esp_timer.h"
#include "esp_log.h"

static const char *TAG = "CTRL";

/**
 * @brief Per channel PD control coefficient settings
 * 
 */
static controller_config_t s_cfg = {
    .roll  = { .kp = 1.0f, .kd = 0.00f, .filter_alpha = 0.96f },
    .pitch = { .kp = 1.0f, .kd = 0.00f, .filter_alpha = 0.96f },
};

static bool s_initialized = false; // Controller initialized
static bool s_state_seeded = false; // Flag to see if controller is 'seeded' (has run with values already)
static int64_t s_last_us = 0; // Time of last correction
static float s_roll_est = 0.0f;
static float s_pitch_est = 0.0f;

esp_err_t controller_init(const controller_config_t *config) {
    if (config) {
        s_cfg = *config;
    }
    s_state_seeded = false;
    s_last_us = 0;
    s_initialized = true;
    ESP_LOGI(TAG, "Controller initialized (Roll Kp=%.2f Kd=%.3f | Pitch Kp=%.2f Kd=%.3f)",
             s_cfg.roll.kp, s_cfg.roll.kd, s_cfg.pitch.kp, s_cfg.pitch.kd);
    return ESP_OK;
}

void controller_reset(void) {
    s_state_seeded = false;
    s_last_us = 0;
}

/**
 * @brief Updates the controller->servos to level
 * @details This piece of code connects the sensor and the servo, levelling the system!
 * 
 * @param imu 
 * @param target_roll_deg 
 * @param target_pitch_deg 
 */
void controller_update(const imu_measurement_t *imu, float target_roll_deg, float target_pitch_deg) {
    // Check to see if the controller, imu pointer, and imu reading are all init'ed and valid
    if (!s_initialized || !imu || !imu->is_valid) {
        return;
    }

    int64_t now_us = esp_timer_get_time(); //time since ESP init in us (like micros() on Arduino)
    if (!s_state_seeded) { // Checks to see if the controller was just initialized
        s_last_us = now_us;
        s_roll_est = imu->roll;
        s_pitch_est = imu->pitch;
        s_state_seeded = true; // Sets this flag to tell the system that it has run already
        servo_driver_set_angle(SERVO_AXIS_ROLL, 0.0f);
        servo_driver_set_angle(SERVO_AXIS_PITCH, 0.0f);
        return;
    }

    float dt = (float)(now_us - s_last_us) / 1000000.0f; //dt between now and the last correction
    s_last_us = now_us;
    if (dt <= 0.0f || dt > 0.1f) {
        dt = 0.01f;
    }

    float a_roll = s_cfg.roll.filter_alpha;
    float a_pitch = s_cfg.pitch.filter_alpha;

    s_roll_est  = a_roll  * (s_roll_est  + imu->gyro_x * dt) + (1.0f - a_roll)  * imu->roll;
    s_pitch_est = a_pitch * (s_pitch_est + imu->gyro_y * dt) + (1.0f - a_pitch) * imu->pitch;

    float roll_err  = target_roll_deg  - s_roll_est;
    float pitch_err = target_pitch_deg - s_pitch_est;

    float roll_cmd  = s_cfg.roll.kp  * roll_err  - s_cfg.roll.kd  * imu->gyro_x;
    float pitch_cmd = s_cfg.pitch.kp * pitch_err - s_cfg.pitch.kd * imu->gyro_y;

    servo_driver_set_angle(SERVO_AXIS_ROLL, roll_cmd);
    servo_driver_set_angle(SERVO_AXIS_PITCH, pitch_cmd);
}
