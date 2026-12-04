#pragma once

#include <stdbool.h>

typedef struct {
    float roll;         //g
    float pitch;        //g
    float yaw;          // For future use
    float gyro_x;       //deg/s
    float gyro_y;       //deg/s
    float gyro_z;       //deg/s
    bool is_valid;
} imu_measurement_t;
