#pragma once

#include <stdbool.h>

typedef struct {
    float roll;
    float pitch;
    float yaw;          // For future use
    float gyro_x;
    float gyro_y;
    float gyro_z;
    bool is_valid;
} imu_measurement_t;
