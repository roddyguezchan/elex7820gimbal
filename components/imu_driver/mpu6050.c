#include "imu.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <math.h>

#define I2C_MASTER_NUM           I2C_NUM_0
#define I2C_MASTER_FREQ_HZ       100000
#define I2C_TIMEOUT_MS           100
#define MPU6050_ADDR             0x68
#define MPU6050_REG_SMPLRT_DIV   0x19
#define MPU6050_REG_CONFIG       0x1A
#define MPU6050_REG_INT_PIN_CFG  0x37
#define MPU6050_REG_INT_ENABLE   0x38
#define MPU6050_REG_ACCEL_XOUT_H 0x3B
#define MPU6050_REG_PWR_MGMT_1   0x6B
#define MPU6050_SDA_GPIO         GPIO_NUM_42
#define MPU6050_SCL_GPIO         GPIO_NUM_2

// Active-LOW, push-pull, 50 us pulse (matches GPIO_INTR_NEGEDGE + pull-up in main.c)
#define MPU6050_INT_PIN_CFG_VAL  0x80
// Internal 8 MHz RC oscillator (avoids gyro-PLL lock issues on 0x72 clone dies)
#define MPU6050_PWR_MGMT_1_VAL   0x00
#define MPU6050_INT_ENABLE_VAL   0x01

static const char *TAG = "MPU6050";
static i2c_master_bus_handle_t s_bus_handle = NULL; // Reps the bus that the IMU is on
static i2c_master_dev_handle_t s_dev_handle = NULL; // Reps the IMU 

// Writes a value to a given register on the IMU
static esp_err_t mpu6050_write_reg(uint8_t reg, uint8_t val) {
    uint8_t data[2] = {reg, val};
    return i2c_master_transmit(s_dev_handle, data, sizeof(data), I2C_TIMEOUT_MS);
}

/**
 * @brief Sets settings for IMU
 * 
 * @return esp_err_t 
 */
static esp_err_t mpu6050_configure_registers(void) {
    // Soft-reset sensor to clear any stale state from prior runs
    esp_err_t err = mpu6050_write_reg(MPU6050_REG_PWR_MGMT_1, 0x80);
    if (err != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(100));

    // Wake MPU6050 (internal 8 MHz oscillator)
    err = mpu6050_write_reg(MPU6050_REG_PWR_MGMT_1, MPU6050_PWR_MGMT_1_VAL);
    if (err != ESP_OK) return err;

    // Set DLPF (~21 Hz accel / ~20 Hz gyro) to reject servo buzz and frame vibration
    err = mpu6050_write_reg(MPU6050_REG_CONFIG, 0x04);
    if (err != ESP_OK) return err;

    // Sample rate = 1000 Hz / (1 + 9) = 100 Hz
    err = mpu6050_write_reg(MPU6050_REG_SMPLRT_DIV, 9);
    if (err != ESP_OK) return err;

    // Configure INT pin (active-LOW, push-pull, 50 us pulse)
    err = mpu6050_write_reg(MPU6050_REG_INT_PIN_CFG, MPU6050_INT_PIN_CFG_VAL);
    if (err != ESP_OK) return err;

    // Enable Data Ready interrupt
    return mpu6050_write_reg(MPU6050_REG_INT_ENABLE, MPU6050_INT_ENABLE_VAL);
}

/**
 * @brief Called to init the IMU's data buses and registers
 * 
 * @return esp_err_t 
 */
esp_err_t imu_init(void) {
    if (s_bus_handle == NULL) { // Check if the bus var is uninit'ed
        i2c_master_bus_config_t bus_config = { // Build I2C bus config struct
            .i2c_port = I2C_MASTER_NUM,
            .sda_io_num = MPU6050_SDA_GPIO,
            .scl_io_num = MPU6050_SCL_GPIO,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .flags.enable_internal_pullup = false,
        };
        ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &s_bus_handle)); // attach handle and check for init errors

        i2c_device_config_t dev_config = { // Build I2C device config struct
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = MPU6050_ADDR,
            .scl_speed_hz = I2C_MASTER_FREQ_HZ,
        };
        ESP_ERROR_CHECK(i2c_master_bus_add_device(s_bus_handle, &dev_config, &s_dev_handle)); // attach handle and check for init errors
    }

    ESP_ERROR_CHECK(mpu6050_configure_registers());

    ESP_LOGI(TAG, "MPU6050 initialized (100 Hz, DLPF ~20 Hz, %d Hz I2C, SDA: GPIO %d, SCL: GPIO %d)",
             I2C_MASTER_FREQ_HZ, MPU6050_SDA_GPIO, MPU6050_SCL_GPIO);
    return ESP_OK;
}

/**
 * @brief Resets the IMU registers. Used in sensor_task for recovery
 * 
 * @return esp_err_t 
 */
esp_err_t imu_recover(void) {
    if (!s_bus_handle) {
        return ESP_ERR_INVALID_STATE;
    }
    ESP_LOGW(TAG, "Resetting I2C bus and reconfiguring MPU6050");
    esp_err_t err = i2c_master_bus_reset(s_bus_handle);
    if (err != ESP_OK) {
        return err;
    }
    // Give the MPU6050 and I2C peripheral a brief settle window after 9-clock bus clear,
    // and retry once if the first post-reset transaction NACKs.
    vTaskDelay(pdMS_TO_TICKS(10));
    err = mpu6050_configure_registers();
    if (err != ESP_OK) {
        vTaskDelay(pdMS_TO_TICKS(10));
        err = mpu6050_configure_registers();
    }
    return err;
}

/**
 * @brief Reads the sensor data off the IMU over I2C
 * 
 * @param measurement ACCEL+GYRO sensor data output struct
 * @return esp_err_t 
 */
esp_err_t imu_read_data(imu_measurement_t *measurement) {
    // Checks for a null pointer for the struct
    // (needs to exist for us to write to)
    if (!measurement) {
        return ESP_ERR_INVALID_ARG;
    }

    // Checks to see that the IMU handle is init'ed
    if (!s_dev_handle) {
        measurement->is_valid = false;
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t buffer[14]; //Alloc for 14 byte response from IMU
    uint8_t reg = MPU6050_REG_ACCEL_XOUT_H; // Reg to req from

    // Req and check for err
    esp_err_t err = i2c_master_transmit_receive(s_dev_handle, &reg, 1, buffer, sizeof(buffer), I2C_TIMEOUT_MS);
    if (err != ESP_OK) {
        measurement->is_valid = false;
        return err;
    }

    // Parse response data
    // BIG ENDIAN!!! (MS BYTE FIRST)
    int16_t ax = (int16_t)((buffer[0] << 8) | buffer[1]);
    int16_t ay = (int16_t)((buffer[2] << 8) | buffer[3]);
    int16_t az = (int16_t)((buffer[4] << 8) | buffer[5]);
    int16_t gx = (int16_t)((buffer[8] << 8) | buffer[9]);
    int16_t gy = (int16_t)((buffer[10] << 8) | buffer[11]);
    int16_t gz = (int16_t)((buffer[12] << 8) | buffer[13]);

    // Convert accel to g's
    // 16384 LSB/s
    float ax_g = (float)ax / 16384.0f;
    float ay_g = (float)ay / 16384.0f;
    float az_g = (float)az / 16384.0f;

    // Find pitch and roll angles from accel
    measurement->pitch = atan2f(-ax_g, sqrtf(ay_g * ay_g + az_g * az_g)) * (180.0f / (float)M_PI);
    measurement->roll  = atan2f(ay_g, az_g) * (180.0f / (float)M_PI);
    measurement->yaw   = 0.0f;

    // Convert gyro to deg/s
    // 131 LSB/(deg/s)
    measurement->gyro_x = (float)gx / 131.0f;
    measurement->gyro_y = (float)gy / 131.0f;
    measurement->gyro_z = (float)gz / 131.0f;
    measurement->is_valid = true;

    return ESP_OK;
}
