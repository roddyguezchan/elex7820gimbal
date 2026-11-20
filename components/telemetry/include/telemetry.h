#pragma once

#include "imu_types.h"

void telemetry_init(void);
void telemetry_log_measurement(const imu_measurement_t *data);
