#include "servo_driver.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include <math.h>

#define SERVO_PWM_RES       LEDC_TIMER_14_BIT
#define SERVO_MAX_DUTY      ((1U << 14) - 1) // 16383
#define SERVO_SPEED_MODE    LEDC_LOW_SPEED_MODE
#define SERVO_TIMER_NUM     LEDC_TIMER_0

static const char *TAG = "SERVO_DRV";

/**
 * @brief Stores servo config state
 * 
 */
typedef struct {
    servo_config_t cfg;
    ledc_channel_t channel;
    int pwm_freq_hz;
    bool initialized;
} servo_state_t;

static servo_state_t s_servos[SERVO_COUNT] = {0};

/**
 * @brief Clamp helper function
 * 
 * @param val Value to clamp
 * @param min_val Clamp low value
 * @param max_val Clamp high value
 * @return float Clamped value
 */
static float clampf(float val, float min_val, float max_val) {
    if (val < min_val) return min_val;
    if (val > max_val) return max_val;
    return val;
}

/**
 * @brief Microseconds to duty cycle helper function
 * 
 * @param pulse_us Desired pulse width in us
 * @param pwm_freq_hz Frequency of wave in Hz
 * @return uint32_t Needed duty cycle
 */
static uint32_t pulse_us_to_duty(float pulse_us, int pwm_freq_hz) {
    float period_us = 1000000.0f / (float)pwm_freq_hz;
    float duty_f = (pulse_us / period_us) * (float)SERVO_MAX_DUTY;
    duty_f = clampf(duty_f, 0.0f, (float)SERVO_MAX_DUTY);
    return (uint32_t)(duty_f + 0.5f);
}

/**
 * @brief Inits servo drivers for a collection of servo config structs
 * @details To drive the servos, we use the LED PWM controllers (LEDC) built into the
 * ESP32. Meant for varying the brightness of LEDs, we use it as a quick and stable
 * square wave generator for controlling the servos.
 * 
 * @param pwm_freq_hz Target PWM wave freq
 * @param configs Servo structs
 * @return esp_err_t 
 */
esp_err_t servo_driver_init(int pwm_freq_hz, const servo_config_t configs[SERVO_COUNT]) {
    if (!configs || pwm_freq_hz <= 0) {
        return ESP_ERR_INVALID_ARG;
    }

    ledc_timer_config_t timer_cfg = {
        .speed_mode      = SERVO_SPEED_MODE,
        .duty_resolution = SERVO_PWM_RES,
        .timer_num       = SERVO_TIMER_NUM,
        .freq_hz         = (uint32_t)pwm_freq_hz,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    esp_err_t err = ledc_timer_config(&timer_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure LEDC timer: %s", esp_err_to_name(err));
        return err;
    }

    for (int i = 0; i < SERVO_COUNT; i++) {
        const servo_config_t *c = &configs[i];
        ledc_channel_t ch = (ledc_channel_t)(LEDC_CHANNEL_0 + i);

        s_servos[i].cfg = *c;
        if (fabsf(s_servos[i].cfg.gain) < 1e-6f && s_servos[i].cfg.gain == 0.0f) {
            s_servos[i].cfg.gain = 1.0f;
        }
        s_servos[i].channel = ch;
        s_servos[i].pwm_freq_hz = pwm_freq_hz;

        uint32_t init_duty = pulse_us_to_duty((float)c->neutral_pulse_us, pwm_freq_hz);

        ledc_channel_config_t ch_cfg = {
            .gpio_num   = c->gpio_num,
            .speed_mode = SERVO_SPEED_MODE,
            .channel    = ch,
            .intr_type  = LEDC_INTR_DISABLE,
            .timer_sel  = SERVO_TIMER_NUM,
            .duty       = init_duty,
            .hpoint     = 0,
        };
        err = ledc_channel_config(&ch_cfg);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to configure servo %d on GPIO %d: %s",
                     i, c->gpio_num, esp_err_to_name(err));
            return err;
        }
        s_servos[i].initialized = true;
    }

    ESP_LOGI(TAG, "Initialized %d servos at %d Hz", SERVO_COUNT, pwm_freq_hz);
    return ESP_OK;
}

/**
 * @brief Directly updates the duty cycle of the LEDC channel a servo is on
 * 
 * @param id Index of servo in s_servos
 * @param pulse_us Desired pulse width in us
 * @return esp_err_t 
 */
esp_err_t servo_driver_set_pulse_us(servo_id_t id, float pulse_us) {
    if (id < 0 || id >= SERVO_COUNT || !s_servos[id].initialized) {
        return ESP_ERR_INVALID_ARG;
    }

    const servo_config_t *c = &s_servos[id].cfg;
    float clamped_us = clampf(pulse_us, (float)c->min_pulse_us, (float)c->max_pulse_us);
    uint32_t duty = pulse_us_to_duty(clamped_us, s_servos[id].pwm_freq_hz);

    esp_err_t err = ledc_set_duty(SERVO_SPEED_MODE, s_servos[id].channel, duty);
    if (err != ESP_OK) return err;
    return ledc_update_duty(SERVO_SPEED_MODE, s_servos[id].channel);
}

/**
 * @brief Used to set the output angle for a given servo
 * 
 * @param id Index of servo in s_servos
 * @param angle_deg Target angle
 * @return esp_err_t 
 */
esp_err_t servo_driver_set_angle(servo_id_t id, float angle_deg) {
    // Checks to see if there are servos to address and if they're initialized
    if (id < 0 || id >= SERVO_COUNT || !s_servos[id].initialized) {
        return ESP_ERR_INVALID_ARG;
    }

    const servo_config_t *c = &s_servos[id].cfg;
    // Div by zero prevention
    if (fabsf(c->max_angle_deg) < 1e-6f) {
        return ESP_ERR_INVALID_STATE;
    }

    float signed_angle = c->invert ? -angle_deg : angle_deg;
    float adjusted_deg = (signed_angle * c->gain) + c->offset_deg;
    float clamped_deg  = clampf(adjusted_deg, -c->angle_limit_deg, c->angle_limit_deg);

    float half_span_us = ((float)c->max_pulse_us - (float)c->min_pulse_us) * 0.5f;
    float pulse_us = (float)c->neutral_pulse_us + (clamped_deg / c->max_angle_deg) * half_span_us;

    return servo_driver_set_pulse_us(id, pulse_us); // This function is what actually sets the duty cycle
}
