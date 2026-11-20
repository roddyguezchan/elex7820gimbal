#pragma once

#include "esp_err.h"
#include "imu_types.h"

esp_err_t imu_init(void);
esp_err_t imu_read_data(imu_measurement_t *measurement);
void imu_register_isr_handler(void *task_handle);
