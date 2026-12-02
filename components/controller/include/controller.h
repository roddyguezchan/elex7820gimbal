#pragma once

#include "esp_err.h"
#include "imu_types.h"

typedef struct {
    float kp;              // Proportional gain (deg command per deg angle error)
    float kd;              // Velocity lead gain (seconds; anticipates base motion ahead of servo lag)
    float filter_tau_s;    // Complementary filter time constant (s), e.g. 0.80f (~alpha 0.988 at 100 Hz)
    float lead_lpf_hz;     // Low-pass cutoff (Hz) on gyro rate fed into kd (<= 0 disables LPF)
    float one_euro_min_hz; // 1-Euro min cutoff (Hz) when stationary (<= 0 disables 1-Euro filter)
    float one_euro_beta;   // 1-Euro speed coefficient (Hz per deg/s); higher = less lag on fast moves
    float one_euro_d_hz;   // 1-Euro derivative cutoff (Hz)
} axis_pd_gains_t;

typedef struct {
    axis_pd_gains_t roll;
    axis_pd_gains_t pitch;
} controller_config_t;

esp_err_t controller_init(const controller_config_t *config);
esp_err_t controller_set_config(const controller_config_t *config);
void controller_get_config(controller_config_t *out_config);
void controller_get_default_config(controller_config_t *out_config);
void controller_update(const imu_measurement_t *imu, float target_roll_deg, float target_pitch_deg);
void controller_reset(void);
