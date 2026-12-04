#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "imu.h"
#include "servo_driver.h"
#include "controller.h"
#include "telemetry.h"
#include "esp_trace.h"

#define MPU_INT_GPIO      GPIO_NUM_1
#define SERVO_ROLL_GPIO   GPIO_NUM_40
#define SERVO_PITCH_GPIO  GPIO_NUM_41
#define SERVO_PWM_FREQ_HZ 200

static const char *TAG = "MAIN";

static QueueHandle_t s_imu_queue = NULL;
static QueueHandle_t s_ctrl_queue = NULL;
static TaskHandle_t s_sensor_task_handle = NULL;

/**
 * @brief Handles the MPU's data ready interrupt
 * 
 * @param arg 
 */
static void IRAM_ATTR mpu_isr_handler(void* arg) {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    vTaskNotifyGiveFromISR((TaskHandle_t)arg, &xHigherPriorityTaskWoken);
    if (xHigherPriorityTaskWoken == pdTRUE) {
        portYIELD_FROM_ISR();
    }
}


static void sensor_task(void *pvParameters) {
    imu_measurement_t measurement;
    uint32_t consecutive_errors = 0;

    while (1) {
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50)) == 0) {
            ESP_LOGW(TAG, "MPU INT timeout; attempting recovery");
            if (imu_recover() == ESP_OK) {
                controller_reset();
            }
            continue;
        }

        esp_err_t err = imu_read_data(&measurement);
        if (err == ESP_OK && measurement.is_valid) {
            consecutive_errors = 0;
            xQueueSend(s_ctrl_queue, &measurement, 0);
            xQueueSend(s_imu_queue, &measurement, 0);
        } else {
            consecutive_errors++;
            ESP_LOGE(TAG, "imu_read_data failed (#%lu): %s",
                     (unsigned long)consecutive_errors, esp_err_to_name(err));
            if (consecutive_errors >= 3) {
                if (imu_recover() == ESP_OK) {
                    controller_reset();
                }
                consecutive_errors = 0;
            }
        }
    }
}

// CONTROLLER/ALGO TASK
// Intakes from the control queue and updates the controller
static void control_task(void *pvParameters) {
    imu_measurement_t data;

    // These are what the system targets (level!)
    const float target_roll_deg = 0.0f;
    const float target_pitch_deg = 0.0f;

    while (1) {
        if (xQueueReceive(s_ctrl_queue, &data, portMAX_DELAY) == pdTRUE) {
            controller_update(&data, target_roll_deg, target_pitch_deg);
        }
    }
}

// TELEMETRY TASK
// In charge of relaying the sensor data out to the 
static void telemetry_task(void *pvParameters) {
    imu_measurement_t data;
    while (1) {
        if (xQueueReceive(s_imu_queue, &data, portMAX_DELAY) == pdTRUE) {
            telemetry_log_measurement(&data);
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }
}

// For SystemView functionality, from esp-idf sysview_tracing example
#if CONFIG_ESP_TRACE_TRANSPORT_APPTRACE
#include "soc/uart_pins.h"
#include "esp_app_trace.h"
esp_trace_open_params_t esp_trace_get_user_params(void)
{
    static esp_apptrace_config_t app_trace_config = APPTRACE_CONFIG_DEFAULT();
#if CONFIG_APPTRACE_DEST_UART
    /* Override default values to use console pins as a uart channel */
    app_trace_config.dest_cfg.uart.tx_pin_num = U0TXD_GPIO_NUM;
    app_trace_config.dest_cfg.uart.rx_pin_num = U0RXD_GPIO_NUM;
#endif

    esp_trace_open_params_t trace_params = {
        .core_cfg = NULL,
        .encoder_name = "sysview",
        .encoder_cfg = NULL,
        .transport_name = "apptrace",
        .transport_cfg = &app_trace_config,
    };
    return trace_params;
}
#elif CONFIG_ESP_TRACE_TRANSPORT_USB_SERIAL_JTAG
esp_trace_open_params_t esp_trace_get_user_params(void)
{
    esp_trace_open_params_t trace_params = {
        .core_cfg = NULL,
        .encoder_name = "sysview",
        .encoder_cfg = NULL,
        .transport_name = "usb_serial_jtag",
        .transport_cfg = NULL,
    };
    return trace_params;
}
#endif

void app_main(void) {
    ESP_LOGI(TAG, "Initializing Self-Leveling Platform Framework...");

    // Crete queues of imu_measurement_t
    s_imu_queue = xQueueCreate(10, sizeof(imu_measurement_t));
    s_ctrl_queue = xQueueCreate(4, sizeof(imu_measurement_t));

    // Initialize IMU
    ESP_ERROR_CHECK(imu_init());

    // Initialize Emax ES9051 servos for Roll (GPIO 40) and Pitch (GPIO 41)
    servo_config_t servos[SERVO_COUNT] = {
        [SERVO_AXIS_ROLL] = {
            .gpio_num         = SERVO_ROLL_GPIO,
            .min_pulse_us     = 600,
            .max_pulse_us     = 2400,
            .neutral_pulse_us = 1500,
            .max_angle_deg    = 90.0f,
            .angle_limit_deg  = 60.0f,
            .gain             = 1.2f,
            .offset_deg       = 11.2f,
            .invert           = false,
        },
        [SERVO_AXIS_PITCH] = {
            .gpio_num         = SERVO_PITCH_GPIO,
            .min_pulse_us     = 600,
            .max_pulse_us     = 2400,
            .neutral_pulse_us = 1500,
            .max_angle_deg    = 90.0f,
            .angle_limit_deg  = 60.0f,
            .gain             = 1.2f,
            .offset_deg       = -7.8f,
            .invert           = false,
        },
    };
    
    ESP_ERROR_CHECK(servo_driver_init(SERVO_PWM_FREQ_HZ, servos));
    ESP_ERROR_CHECK(controller_init(NULL));

    // Configure GPIO Interrupt for MPU6050 Data Ready (active-LOW pulse on MPU_INT_GPIO)
    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    gpio_reset_pin(MPU_INT_GPIO);
    gpio_config_t int_gpio_cfg = {
        .pin_bit_mask = (1ULL << MPU_INT_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE,
    };
    ESP_ERROR_CHECK(gpio_config(&int_gpio_cfg));

    // Create Tasks
    xTaskCreate(sensor_task, "sensor_task", 4096, NULL, 5, &s_sensor_task_handle);
    xTaskCreate(control_task, "control_task", 4096, NULL, 4, NULL);
    xTaskCreate(telemetry_task, "telemetry_task", 4096, NULL, 3, NULL);

    // Register ISR handler callback after task handle is created
    ESP_ERROR_CHECK(gpio_isr_handler_add(MPU_INT_GPIO, mpu_isr_handler, (void*)s_sensor_task_handle));

    ESP_LOGI(TAG, "Initialization Complete");
}
