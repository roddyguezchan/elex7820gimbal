#include "telemetry.h"
#include "esp_log.h"

static const char *TAG = "TELEMETRY";

void telemetry_init(void) {
    ESP_LOGI(TAG, "Telemetry module initialized");
}

void telemetry_log_measurement(const imu_measurement_t *data) {
    if (data->is_valid) {
        ESP_LOGI(TAG, "R:%.1f | P:%.1f | GX:%.1f | GY:%.1f", 
                 data->roll, data->pitch, data->gyro_x, data->gyro_y);
    } else {
        ESP_LOGW(TAG, "Invalid IMU data.");
    }
}
