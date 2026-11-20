#include "imu.h"
#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include <math.h>

#define I2C_MASTER_NUM           I2C_NUM_0
#define I2C_MASTER_FREQ_HZ       100000
#define MPU6050_ADDR             0x68
#define MPU6050_REG_SMPLRT_DIV   0x19
#define MPU6050_REG_CONFIG       0x1A
#define MPU6050_REG_INT_ENABLE   0x38
#define MPU6050_REG_ACCEL_XOUT_H 0x3B
#define MPU6050_REG_PWR_MGMT_1   0x6B
#define MPU6050_INT_GPIO         GPIO_NUM_42
#define MPU6050_SDA_GPIO         GPIO_NUM_2
#define MPU6050_SCL_GPIO         GPIO_NUM_1

static const char *TAG = "MPU6050";
static i2c_master_dev_handle_t s_dev_handle = NULL;

static esp_err_t mpu6050_write_reg(uint8_t reg, uint8_t val) {
    uint8_t data[2] = {reg, val};
    return i2c_master_transmit(s_dev_handle, data, sizeof(data), pdMS_TO_TICKS(100));
}

esp_err_t imu_init(void) {
    i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_MASTER_NUM,
        .sda_io_num = MPU6050_SDA_GPIO,
        .scl_io_num = MPU6050_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus_handle = NULL;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &bus_handle));

    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MPU6050_ADDR,
        .scl_speed_hz = I2C_MASTER_FREQ_HZ,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev_config, &s_dev_handle));

    // Wake MPU6050
    ESP_ERROR_CHECK(mpu6050_write_reg(MPU6050_REG_PWR_MGMT_1, 0x01));
    // Set DLPF
    ESP_ERROR_CHECK(mpu6050_write_reg(MPU6050_REG_CONFIG, 0x03));
    // Sample rate = 1000 Hz / (1 + 9) = 100 Hz
    ESP_ERROR_CHECK(mpu6050_write_reg(MPU6050_REG_SMPLRT_DIV, 9));
    // Enable Data Ready interrupt
    ESP_ERROR_CHECK(mpu6050_write_reg(MPU6050_REG_INT_ENABLE, 0x01));

    ESP_LOGI(TAG, "MPU6050 initialized (100 Hz, 100 kHz I2C, SDA: GPIO 2, SCL: GPIO 1)");
    return ESP_OK;
}

void imu_register_isr_handler(void *task_handle) {
    gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_NEGEDGE,
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = (1ULL << MPU6050_INT_GPIO),
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io_conf));
    (void)task_handle;
}

esp_err_t imu_read_data(imu_measurement_t *measurement) {
    if (!measurement) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t buffer[14];
    uint8_t reg = MPU6050_REG_ACCEL_XOUT_H;

    esp_err_t err = i2c_master_transmit_receive(s_dev_handle, &reg, 1, buffer, sizeof(buffer), pdMS_TO_TICKS(100));
    if (err != ESP_OK) {
        measurement->is_valid = false;
        return err;
    }

    int16_t ax = (int16_t)((buffer[0] << 8) | buffer[1]);
    int16_t ay = (int16_t)((buffer[2] << 8) | buffer[3]);
    int16_t az = (int16_t)((buffer[4] << 8) | buffer[5]);
    int16_t gx = (int16_t)((buffer[8] << 8) | buffer[9]);
    int16_t gy = (int16_t)((buffer[10] << 8) | buffer[11]);
    int16_t gz = (int16_t)((buffer[12] << 8) | buffer[13]);

    float ax_g = (float)ax / 16384.0f;
    float ay_g = (float)ay / 16384.0f;
    float az_g = (float)az / 16384.0f;

    measurement->pitch = atan2f(-ax_g, sqrtf(ay_g * ay_g + az_g * az_g)) * (180.0f / (float)M_PI);
    measurement->roll  = atan2f(ay_g, az_g) * (180.0f / (float)M_PI);
    measurement->yaw   = 0.0f;

    measurement->gyro_x = (float)gx / 131.0f;
    measurement->gyro_y = (float)gy / 131.0f;
    measurement->gyro_z = (float)gz / 131.0f;
    measurement->is_valid = true;

    return ESP_OK;
}
