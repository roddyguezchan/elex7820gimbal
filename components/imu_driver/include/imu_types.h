#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float roll;
    float pitch;
    float yaw;            // For future use
    float gyro_x;
    float gyro_y;
    float gyro_z;
    float accel_norm_g;   // |a| in g (~1.0 when stationary) for vibration/motion gating
    int64_t timestamp_us; // Sample capture timestamp (us); 0 if unset
    bool is_valid;
} imu_measurement_t;
