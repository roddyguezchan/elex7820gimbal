#include "imu.h"
#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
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
#define MPU6050_REG_INT_STATUS   0x3A
#define MPU6050_REG_ACCEL_XOUT_H 0x3B
#define MPU6050_REG_PWR_MGMT_1   0x6B
#define MPU6050_REG_WHO_AM_I     0x75
#define MPU6050_INT_GPIO         GPIO_NUM_1
#define MPU6050_SDA_GPIO         GPIO_NUM_42
#define MPU6050_SCL_GPIO         GPIO_NUM_2

// Active-LOW, push-pull, 50 us pulse (matches GPIO_INTR_NEGEDGE + pull-up)
#define MPU6050_INT_PIN_CFG_VAL  0x80
// Internal 8 MHz RC oscillator (avoids gyro-PLL lock issues on 0x72 clone dies)
#define MPU6050_PWR_MGMT_1_VAL   0x00
#define MPU6050_INT_ENABLE_VAL   0x01

static const char *TAG = "MPU6050";
static i2c_master_bus_handle_t s_bus_handle = NULL;
static i2c_master_dev_handle_t s_dev_handle = NULL;
static float s_gyro_bias_x = 0.0f;
static float s_gyro_bias_y = 0.0f;
static float s_gyro_bias_z = 0.0f;

static esp_err_t mpu6050_write_reg(uint8_t reg, uint8_t val) {
    uint8_t data[2] = {reg, val};
    return i2c_master_transmit(s_dev_handle, data, sizeof(data), I2C_TIMEOUT_MS);
}

static esp_err_t mpu6050_read_reg(uint8_t reg, uint8_t *val) {
    return i2c_master_transmit_receive(s_dev_handle, &reg, 1, val, 1, I2C_TIMEOUT_MS);
}

static esp_err_t mpu6050_configure_registers(void) {
    // Soft-reset sensor to clear any stale register/FSM state from prior runs
    esp_err_t err = mpu6050_write_reg(MPU6050_REG_PWR_MGMT_1, 0x80);
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(100));

    uint8_t who_am_i = 0;
    err = mpu6050_read_reg(MPU6050_REG_WHO_AM_I, &who_am_i);
    if (err != ESP_OK) {
        return err;
    }
    if (who_am_i != MPU6050_ADDR) {
        ESP_LOGW(TAG, "Unexpected WHO_AM_I: 0x%02X (expected 0x%02X)", who_am_i, MPU6050_ADDR);
    }

    // Wake MPU6050 (internal 8 MHz oscillator)
    err = mpu6050_write_reg(MPU6050_REG_PWR_MGMT_1, MPU6050_PWR_MGMT_1_VAL);
    if (err != ESP_OK) {
        return err;
    }
    // Set DLPF (~21 Hz accel / ~20 Hz gyro) to reject servo buzz and frame vibration
    err = mpu6050_write_reg(MPU6050_REG_CONFIG, 0x04);
    if (err != ESP_OK) {
        return err;
    }
    // Sample rate = 1000 Hz / (1 + 9) = 100 Hz
    err = mpu6050_write_reg(MPU6050_REG_SMPLRT_DIV, 9);
    if (err != ESP_OK) {
        return err;
    }
    // Configure INT pin explicitly (active-LOW, push-pull, 50 us pulse)
    err = mpu6050_write_reg(MPU6050_REG_INT_PIN_CFG, MPU6050_INT_PIN_CFG_VAL);
    if (err != ESP_OK) {
        return err;
    }
    // Enable Data Ready interrupt
    return mpu6050_write_reg(MPU6050_REG_INT_ENABLE, MPU6050_INT_ENABLE_VAL);
}

static esp_err_t mpu6050_bus_init(void) {
    i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_MASTER_NUM,
        .sda_io_num = MPU6050_SDA_GPIO,
        .scl_io_num = MPU6050_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = false,
    };
    esp_err_t err = i2c_new_master_bus(&bus_config, &s_bus_handle);
    if (err != ESP_OK) {
        return err;
    }

    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MPU6050_ADDR,
        .scl_speed_hz = I2C_MASTER_FREQ_HZ,
    };
    err = i2c_master_bus_add_device(s_bus_handle, &dev_config, &s_dev_handle);
    if (err != ESP_OK) {
        i2c_del_master_bus(s_bus_handle);
        s_bus_handle = NULL;
        return err;
    }

    return ESP_OK;
}

static void mpu6050_bus_deinit(void) {
    if (s_dev_handle) {
        i2c_master_bus_rm_device(s_dev_handle);
        s_dev_handle = NULL;
    }
    if (s_bus_handle) {
        i2c_del_master_bus(s_bus_handle);
        s_bus_handle = NULL;
    }
}

static void mpu6050_bitbang_clear_bus(int *sda_after, int *scl_after) {
    gpio_config_t od_cfg = {
        .pin_bit_mask = (1ULL << MPU6050_SDA_GPIO) | (1ULL << MPU6050_SCL_GPIO),
        .mode = GPIO_MODE_INPUT_OUTPUT_OD,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&od_cfg);
    gpio_set_level(MPU6050_SDA_GPIO, 1);
    gpio_set_level(MPU6050_SCL_GPIO, 1);
    esp_rom_delay_us(10);

    // Clock out up to 9 pulses if slave is holding SDA low mid-byte
    for (int i = 0; i < 9 && gpio_get_level(MPU6050_SDA_GPIO) == 0; i++) {
        gpio_set_level(MPU6050_SCL_GPIO, 0);
        esp_rom_delay_us(10);
        gpio_set_level(MPU6050_SCL_GPIO, 1);
        esp_rom_delay_us(10);
    }

    // Generate a clean STOP condition (SDA: 0 -> 1 while SCL=1)
    gpio_set_level(MPU6050_SCL_GPIO, 0);
    esp_rom_delay_us(10);
    gpio_set_level(MPU6050_SDA_GPIO, 0);
    esp_rom_delay_us(10);
    gpio_set_level(MPU6050_SCL_GPIO, 1);
    esp_rom_delay_us(10);
    gpio_set_level(MPU6050_SDA_GPIO, 1);
    esp_rom_delay_us(10);

    // Sample levels while GPIO input buffers are still enabled
    if (sda_after) *sda_after = gpio_get_level(MPU6050_SDA_GPIO);
    if (scl_after) *scl_after = gpio_get_level(MPU6050_SCL_GPIO);

    // Release GPIO reservation before i2c_new_master_bus() reclaims the pins
    gpio_reset_pin(MPU6050_SDA_GPIO);
    gpio_reset_pin(MPU6050_SCL_GPIO);
}

esp_err_t imu_init(void) {
    if (s_bus_handle == NULL) {
        ESP_ERROR_CHECK(mpu6050_bus_init());
    }

    ESP_ERROR_CHECK(mpu6050_configure_registers());

    ESP_LOGI(TAG, "MPU6050 initialized (100 Hz, DLPF ~20 Hz, %d Hz I2C, SDA: GPIO %d, SCL: GPIO %d, INT: GPIO %d)",
             I2C_MASTER_FREQ_HZ, MPU6050_SDA_GPIO, MPU6050_SCL_GPIO, MPU6050_INT_GPIO);
    return ESP_OK;
}

esp_err_t imu_calibrate_gyro(int num_samples) {
    if (num_samples <= 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_dev_handle) {
        return ESP_ERR_INVALID_STATE;
    }

    ESP_LOGI(TAG, "Calibrating gyro bias (%d samples) - keep base stationary...", num_samples);

    float prev_bx = s_gyro_bias_x;
    float prev_by = s_gyro_bias_y;
    float prev_bz = s_gyro_bias_z;
    s_gyro_bias_x = 0.0f;
    s_gyro_bias_y = 0.0f;
    s_gyro_bias_z = 0.0f;

    double sum_x = 0.0;
    double sum_y = 0.0;
    double sum_z = 0.0;
    int valid_count = 0;

    for (int i = 0; i < num_samples; i++) {
        vTaskDelay(pdMS_TO_TICKS(10));
        imu_measurement_t m = {0};
        if (imu_read_data(&m) == ESP_OK && m.is_valid) {
            // Reject samples if the base is actively moving during startup
            if (fabsf(m.gyro_x) < 25.0f && fabsf(m.gyro_y) < 25.0f && fabsf(m.gyro_z) < 25.0f) {
                sum_x += m.gyro_x;
                sum_y += m.gyro_y;
                sum_z += m.gyro_z;
                valid_count++;
            }
        }
    }

    if (valid_count < (num_samples / 2)) {
        s_gyro_bias_x = prev_bx;
        s_gyro_bias_y = prev_by;
        s_gyro_bias_z = prev_bz;
        ESP_LOGW(TAG, "Gyro calibration skipped (%d/%d stationary samples); keeping bias X=%.2f Y=%.2f Z=%.2f deg/s",
                 valid_count, num_samples, s_gyro_bias_x, s_gyro_bias_y, s_gyro_bias_z);
        return ESP_ERR_INVALID_RESPONSE;
    }

    s_gyro_bias_x = (float)(sum_x / valid_count);
    s_gyro_bias_y = (float)(sum_y / valid_count);
    s_gyro_bias_z = (float)(sum_z / valid_count);
    ESP_LOGI(TAG, "Gyro bias calibrated (%d/%d samples): X=%.2f Y=%.2f Z=%.2f deg/s",
             valid_count, num_samples, s_gyro_bias_x, s_gyro_bias_y, s_gyro_bias_z);
    return ESP_OK;
}

esp_err_t imu_read_diag(imu_diag_t *diag) {
    if (!diag) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_dev_handle) {
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = mpu6050_read_reg(MPU6050_REG_WHO_AM_I, &diag->who_am_i);
    if (err != ESP_OK) return err;
    err = mpu6050_read_reg(MPU6050_REG_PWR_MGMT_1, &diag->pwr_mgmt_1);
    if (err != ESP_OK) return err;
    err = mpu6050_read_reg(MPU6050_REG_INT_PIN_CFG, &diag->int_pin_cfg);
    if (err != ESP_OK) return err;
    err = mpu6050_read_reg(MPU6050_REG_INT_ENABLE, &diag->int_enable);
    if (err != ESP_OK) return err;
    return mpu6050_read_reg(MPU6050_REG_INT_STATUS, &diag->int_status);
}

esp_err_t imu_recover(void) {
    int sda = gpio_get_level(MPU6050_SDA_GPIO);
    int scl = gpio_get_level(MPU6050_SCL_GPIO);
    ESP_LOGW(TAG, "Rebuilding I2C bus (before: SDA=%d, SCL=%d)", sda, scl);

    mpu6050_bus_deinit();
    if (sda == 0 || scl == 0) {
        mpu6050_bitbang_clear_bus(&sda, &scl);
    }

    esp_err_t err = mpu6050_bus_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "mpu6050_bus_init failed: %s (after clear: SDA=%d, SCL=%d)",
                 esp_err_to_name(err), sda, scl);
        return err;
    }

    imu_diag_t diag = {0};
    err = imu_read_diag(&diag);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Post-rebuild read failed: %s (after clear: SDA=%d, SCL=%d)",
                 esp_err_to_name(err), sda, scl);
        return err;
    }

    if (diag.pwr_mgmt_1 != MPU6050_PWR_MGMT_1_VAL ||
        diag.int_pin_cfg != MPU6050_INT_PIN_CFG_VAL ||
        diag.int_enable != MPU6050_INT_ENABLE_VAL) {
        ESP_LOGW(TAG, "Reconfiguring MPU6050 (PWR=0x%02X, CFG=0x%02X, EN=0x%02X)",
                 diag.pwr_mgmt_1, diag.int_pin_cfg, diag.int_enable);
        err = mpu6050_configure_registers();
        if (err != ESP_OK) {
            return err;
        }
    }

    imu_measurement_t test_m = {0};
    esp_err_t burst_err = imu_read_data(&test_m);
    ESP_LOGW(TAG, "Post-rebuild diag OK (PWR=0x%02X EN=0x%02X), 14B read=%s",
             diag.pwr_mgmt_1, diag.int_enable, esp_err_to_name(burst_err));

    return burst_err;
}

esp_err_t imu_read_data(imu_measurement_t *measurement) {
    if (!measurement) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_dev_handle) {
        measurement->is_valid = false;
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t buffer[14];
    uint8_t reg = MPU6050_REG_ACCEL_XOUT_H;

    esp_err_t err = i2c_master_transmit_receive(s_dev_handle, &reg, 1, buffer, sizeof(buffer), I2C_TIMEOUT_MS);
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
    measurement->accel_norm_g = sqrtf(ax_g * ax_g + ay_g * ay_g + az_g * az_g);

    measurement->gyro_x = ((float)gx / 131.0f) - s_gyro_bias_x;
    measurement->gyro_y = ((float)gy / 131.0f) - s_gyro_bias_y;
    measurement->gyro_z = ((float)gz / 131.0f) - s_gyro_bias_z;
    measurement->timestamp_us = 0;
    measurement->is_valid = true;

    return ESP_OK;
}
