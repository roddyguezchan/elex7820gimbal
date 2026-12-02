#pragma once

#include "esp_err.h"
#include "controller.h"
#include "servo_driver.h"
#include <stdbool.h>

typedef struct {
    void (*request_gyro_cal)(void);
    void (*set_telemetry_enabled)(bool enabled);
    bool (*get_telemetry_enabled)(void);
    servo_config_t default_servos[SERVO_COUNT];
    int default_pwm_freq_hz;
} tuner_cli_config_t;

esp_err_t tuner_nvs_init(void);
bool tuner_nvs_load(controller_config_t *ctrl_cfg,
                    servo_config_t servos[SERVO_COUNT],
                    int *pwm_freq_hz);
esp_err_t tuner_nvs_save(void);
esp_err_t tuner_nvs_erase(void);

esp_err_t tuner_cli_start(const tuner_cli_config_t *cfg);
