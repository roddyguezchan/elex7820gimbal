#pragma once

#include "esp_err.h"
#include <stdbool.h>

typedef enum {
    SERVO_AXIS_ROLL = 0,
    SERVO_AXIS_PITCH,
    SERVO_COUNT
} servo_id_t;

typedef struct {
    int gpio_num;
    int min_pulse_us;
    int max_pulse_us;
    int neutral_pulse_us;
    float max_angle_deg;    // Half-span angle corresponding to (max_pulse_us - min_pulse_us)/2
    float angle_limit_deg;  // Safety clamp on commanded output angle (in servo degrees)
    float gain;             // Command multiplier (default 1.0f)
    float offset_deg;       // Mechanical zero trim in degrees applied after gain/invert
    bool invert;
} servo_config_t;

esp_err_t servo_driver_init(int pwm_freq_hz, const servo_config_t configs[SERVO_COUNT]);
esp_err_t servo_driver_set_angle(servo_id_t id, float angle_deg);
esp_err_t servo_driver_set_pulse_us(servo_id_t id, float pulse_us);
esp_err_t servo_driver_get_config(servo_id_t id, servo_config_t *out_cfg);
esp_err_t servo_driver_set_offset(servo_id_t id, float offset_deg);
esp_err_t servo_driver_set_gain(servo_id_t id, float gain);
esp_err_t servo_driver_set_invert(servo_id_t id, bool invert);
esp_err_t servo_driver_set_angle_limit(servo_id_t id, float angle_limit_deg);
esp_err_t servo_driver_set_pwm_freq(int pwm_freq_hz);
int servo_driver_get_pwm_freq(void);
