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
    float max_angle_deg;
    float angle_limit_deg;
    bool invert;
} servo_config_t;

esp_err_t servo_driver_init(int pwm_freq_hz, const servo_config_t configs[SERVO_COUNT]);
esp_err_t servo_driver_set_angle(servo_id_t id, float angle_deg);
esp_err_t servo_driver_set_pulse_us(servo_id_t id, float pulse_us);
