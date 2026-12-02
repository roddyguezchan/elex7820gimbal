#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "imu.h"
#include "servo_driver.h"
#include "controller.h"
#include "telemetry.h"
#include "tuner_cli.h"
#include "esp_trace.h"

#define MPU_INT_GPIO      GPIO_NUM_1
#define SERVO_ROLL_GPIO   GPIO_NUM_40
#define SERVO_PITCH_GPIO  GPIO_NUM_41
// 100 Hz matches the 100 Hz MPU6050 rate 1:1 (Emax ES9051 is a digital servo; 200 Hz can also be tested if it stays cool)
#define SERVO_PWM_FREQ_HZ 100
#define GYRO_CAL_SAMPLES  150

static const char *TAG = "MAIN";

static QueueHandle_t s_imu_queue = NULL;
static QueueHandle_t s_ctrl_queue = NULL;
static TaskHandle_t s_sensor_task_handle = NULL;
static portMUX_TYPE s_isr_mux = portMUX_INITIALIZER_UNLOCKED;
static int64_t s_isr_timestamp_us = 0;
static volatile bool s_telemetry_enabled = true;
static volatile bool s_recal_requested = false;

static void request_gyro_cal(void) {
    s_recal_requested = true;
}

static void set_telemetry_enabled(bool enabled) {
    s_telemetry_enabled = enabled;
}

static bool get_telemetry_enabled(void) {
    return s_telemetry_enabled;
}

static void IRAM_ATTR mpu_isr_handler(void* arg) {
    int64_t now_us = esp_timer_get_time();
    portENTER_CRITICAL_ISR(&s_isr_mux);
    s_isr_timestamp_us = now_us;
    portEXIT_CRITICAL_ISR(&s_isr_mux);

    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    vTaskNotifyGiveFromISR((TaskHandle_t)arg, &xHigherPriorityTaskWoken);
    if (xHigherPriorityTaskWoken == pdTRUE) {
        portYIELD_FROM_ISR();
    }
}

/**
 * @brief 
 * 
 * @param pvParameters 
 */
static void sensor_task(void *pvParameters) {
    imu_measurement_t measurement;
    uint32_t consecutive_errors = 0;
    uint32_t missed_isr_count = 0;
    bool in_isr_dropout = false;
    bool in_i2c_dropout = false;

    while (1) {
        if (s_recal_requested) {
            s_recal_requested = false;
            (void)imu_calibrate_gyro(GYRO_CAL_SAMPLES);
            controller_reset();
            (void)ulTaskNotifyTake(pdTRUE, 0);
            continue;
        }

        uint32_t notified = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));
        if (notified == 0) {
            missed_isr_count++;
            if (!in_isr_dropout || (missed_isr_count % 20 == 0)) {
                imu_diag_t diag = {0};
                esp_err_t diag_err = imu_read_diag(&diag);
                ESP_LOGW(TAG, "MPU INT timeout (missed=%lu, GPIO%d=%d, diag=%s, WHO=0x%02X PWR=0x%02X CFG=0x%02X EN=0x%02X ST=0x%02X)",
                         (unsigned long)missed_isr_count,
                         MPU_INT_GPIO,
                         gpio_get_level(MPU_INT_GPIO),
                         esp_err_to_name(diag_err),
                         diag.who_am_i, diag.pwr_mgmt_1, diag.int_pin_cfg,
                         diag.int_enable, diag.int_status);
            }
            in_isr_dropout = true;
            if (missed_isr_count % 20 == 1) {
                imu_recover();
            }
        } else {
            if (in_isr_dropout) {
                ESP_LOGI(TAG, "MPU INT recovered after %lu missed intervals",
                         (unsigned long)missed_isr_count);
                in_isr_dropout = false;
            }
            missed_isr_count = 0;
        }

        int64_t sample_ts_us = 0;
        if (notified > 0) {
            portENTER_CRITICAL(&s_isr_mux);
            sample_ts_us = s_isr_timestamp_us;
            portEXIT_CRITICAL(&s_isr_mux);
        } else {
            sample_ts_us = esp_timer_get_time();
        }

        esp_err_t err = imu_read_data(&measurement);
        if (err == ESP_OK && measurement.is_valid) {
            measurement.timestamp_us = sample_ts_us;
            if (in_i2c_dropout) {
                ESP_LOGI(TAG, "IMU I2C recovered after %lu errors",
                         (unsigned long)consecutive_errors);
                in_i2c_dropout = false;
            }
            consecutive_errors = 0;
            xQueueOverwrite(s_ctrl_queue, &measurement);
            xQueueOverwrite(s_imu_queue, &measurement);
        } else {
            consecutive_errors++;
            if (!in_i2c_dropout || (consecutive_errors % 20 == 0)) {
                ESP_LOGE(TAG, "imu_read_data failed (#%lu): %s",
                         (unsigned long)consecutive_errors, esp_err_to_name(err));
            }
            in_i2c_dropout = true;
            if (consecutive_errors == 3 || (consecutive_errors % 20 == 0)) {
                imu_recover();
            }
        }
    }
}

static void control_task(void *pvParameters) {
    imu_measurement_t data;
    const float target_roll_deg = 0.0f;
    const float target_pitch_deg = 0.0f;

    while (1) {
        if (xQueueReceive(s_ctrl_queue, &data, portMAX_DELAY) == pdTRUE) {
            controller_update(&data, target_roll_deg, target_pitch_deg);
        }
    }
}

static void telemetry_task(void *pvParameters) {
    imu_measurement_t data;
    while (1) {
        if (xQueueReceive(s_imu_queue, &data, portMAX_DELAY) == pdTRUE) {
            if (s_telemetry_enabled) {
                telemetry_log_measurement(&data);
            }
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

    // Length-1 overwrite mailboxes ensure control and telemetry always read the freshest sample
    s_imu_queue = xQueueCreate(1, sizeof(imu_measurement_t));
    s_ctrl_queue = xQueueCreate(1, sizeof(imu_measurement_t));

    // Compile-time default servo and controller settings (overlaid by NVS if a saved tune exists)
    const servo_config_t default_servos[SERVO_COUNT] = {
        [SERVO_AXIS_ROLL] = {
            .gpio_num         = SERVO_ROLL_GPIO,
            .min_pulse_us     = 600,
            .max_pulse_us     = 2400,
            .neutral_pulse_us = 1500,
            .max_angle_deg    = 90.0f,
            .angle_limit_deg  = 60.0f,
            .gain             = 1.2f,
            .offset_deg       = 9.0f,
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
            .offset_deg       = -10.0f,
            .invert           = false,
        },
    };
    servo_config_t servos[SERVO_COUNT] = { default_servos[0], default_servos[1] };
    int pwm_freq_hz = SERVO_PWM_FREQ_HZ;
    controller_config_t ctrl_cfg = {0};
    controller_get_default_config(&ctrl_cfg);

    (void)tuner_nvs_init();
    (void)tuner_nvs_load(&ctrl_cfg, servos, &pwm_freq_hz);

    // Initialize Emax ES9051 servos first so they hold steady at neutral during gyro calibration
    ESP_ERROR_CHECK(servo_driver_init(pwm_freq_hz, servos));

    // Initialize IMU and calibrate stationary gyro bias (~1.5 s)
    ESP_ERROR_CHECK(imu_init());
    (void)imu_calibrate_gyro(GYRO_CAL_SAMPLES);

    ESP_ERROR_CHECK(controller_init(&ctrl_cfg));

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

    // Start live USB Serial/JTAG tuning CLI (lowest priority so control loop is never preempted)
    tuner_cli_config_t cli_cfg = {
        .request_gyro_cal      = request_gyro_cal,
        .set_telemetry_enabled = set_telemetry_enabled,
        .get_telemetry_enabled = get_telemetry_enabled,
        .default_servos        = { default_servos[0], default_servos[1] },
        .default_pwm_freq_hz   = SERVO_PWM_FREQ_HZ,
    };
    ESP_ERROR_CHECK(tuner_cli_start(&cli_cfg));

    ESP_LOGI(TAG, "Initialization Complete");
}
