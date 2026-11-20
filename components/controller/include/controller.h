#pragma once

#include "esp_err.h"
#include "imu_types.h"

typedef struct {
    float kp;            // Proportional gain (deg command per deg angle error)
    float kd;            // Derivative / rate damping gain (deg command per deg/s gyro)
    float filter_alpha;  // Complementary filter weight (0.0 - 1.0), e.g. 0.96f
} axis_pd_gains_t;

typedef struct {
    axis_pd_gains_t roll;
    axis_pd_gains_t pitch;
} controller_config_t;

esp_err_t controller_init(const controller_config_t *config);
void controller_update(const imu_measurement_t *imu, float target_roll_deg, float target_pitch_deg);
void controller_reset(void);
