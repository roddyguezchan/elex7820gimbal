#pragma once

#include "esp_err.h"
#include "imu_types.h"

esp_err_t imu_init(void);
esp_err_t imu_read_data(imu_measurement_t *measurement);
esp_err_t imu_recover(void);
