#pragma once

#include "esp_err.h"
#include "imu_types.h"
#include <stdint.h>

typedef struct {
    uint8_t who_am_i;
    uint8_t pwr_mgmt_1;
    uint8_t int_pin_cfg;
    uint8_t int_enable;
    uint8_t int_status;
} imu_diag_t;

esp_err_t imu_init(void);
esp_err_t imu_calibrate_gyro(int num_samples);
esp_err_t imu_read_data(imu_measurement_t *measurement);
esp_err_t imu_recover(void);
esp_err_t imu_read_diag(imu_diag_t *diag);
