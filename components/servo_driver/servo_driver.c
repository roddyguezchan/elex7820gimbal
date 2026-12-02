#include "servo_driver.h"
#include "driver/ledc.h"
#include "freertos/FreeRTOS.h"
#include "esp_log.h"
#include <math.h>

#define SERVO_PWM_RES       LEDC_TIMER_14_BIT
#define SERVO_MAX_DUTY      ((1U << 14) - 1) // 16383
#define SERVO_SPEED_MODE    LEDC_LOW_SPEED_MODE
#define SERVO_TIMER_NUM     LEDC_TIMER_0
#define SERVO_MIN_PWM_HZ    50
#define SERVO_MAX_PWM_HZ    300

static const char *TAG = "SERVO_DRV";

typedef struct {
    servo_config_t cfg;
    ledc_channel_t channel;
    int pwm_freq_hz;
    float last_angle_deg;
    bool initialized;
} servo_state_t;

static portMUX_TYPE s_servo_mux = portMUX_INITIALIZER_UNLOCKED;
static servo_state_t s_servos[SERVO_COUNT] = {0};

static float clampf(float val, float min_val, float max_val) {
    if (val < min_val) return min_val;
    if (val > max_val) return max_val;
    return val;
}

static uint32_t pulse_us_to_duty(float pulse_us, int pwm_freq_hz) {
    float period_us = 1000000.0f / (float)pwm_freq_hz;
    float duty_f = (pulse_us / period_us) * (float)SERVO_MAX_DUTY;
    duty_f = clampf(duty_f, 0.0f, (float)SERVO_MAX_DUTY);
    return (uint32_t)(duty_f + 0.5f);
}

esp_err_t servo_driver_init(int pwm_freq_hz, const servo_config_t configs[SERVO_COUNT]) {
    if (!configs || pwm_freq_hz < SERVO_MIN_PWM_HZ || pwm_freq_hz > SERVO_MAX_PWM_HZ) {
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

        servo_config_t cfg_copy = *c;
        if (fabsf(cfg_copy.gain) < 1e-6f && cfg_copy.gain == 0.0f) {
            cfg_copy.gain = 1.0f;
        }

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

        portENTER_CRITICAL(&s_servo_mux);
        s_servos[i].cfg = cfg_copy;
        s_servos[i].channel = ch;
        s_servos[i].pwm_freq_hz = pwm_freq_hz;
        s_servos[i].last_angle_deg = 0.0f;
        s_servos[i].initialized = true;
        portEXIT_CRITICAL(&s_servo_mux);
    }

    ESP_LOGI(TAG, "Initialized %d servos at %d Hz", SERVO_COUNT, pwm_freq_hz);
    return ESP_OK;
}

esp_err_t servo_driver_set_pulse_us(servo_id_t id, float pulse_us) {
    if (id < 0 || id >= SERVO_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }

    servo_config_t cfg;
    ledc_channel_t ch;
    int pwm_freq_hz;
    bool initialized;

    portENTER_CRITICAL(&s_servo_mux);
    initialized = s_servos[id].initialized;
    cfg = s_servos[id].cfg;
    ch = s_servos[id].channel;
    pwm_freq_hz = s_servos[id].pwm_freq_hz;
    portEXIT_CRITICAL(&s_servo_mux);

    if (!initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    float clamped_us = clampf(pulse_us, (float)cfg.min_pulse_us, (float)cfg.max_pulse_us);
    uint32_t duty = pulse_us_to_duty(clamped_us, pwm_freq_hz);

    esp_err_t err = ledc_set_duty(SERVO_SPEED_MODE, ch, duty);
    if (err != ESP_OK) return err;
    return ledc_update_duty(SERVO_SPEED_MODE, ch);
}

esp_err_t servo_driver_set_angle(servo_id_t id, float angle_deg) {
    if (id < 0 || id >= SERVO_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }

    servo_config_t cfg;
    bool initialized;

    portENTER_CRITICAL(&s_servo_mux);
    initialized = s_servos[id].initialized;
    if (initialized) {
        s_servos[id].last_angle_deg = angle_deg;
        cfg = s_servos[id].cfg;
    }
    portEXIT_CRITICAL(&s_servo_mux);

    if (!initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (fabsf(cfg.max_angle_deg) < 1e-6f) {
        return ESP_ERR_INVALID_STATE;
    }

    float signed_angle = cfg.invert ? -angle_deg : angle_deg;
    float adjusted_deg = (signed_angle * cfg.gain) + cfg.offset_deg;
    float clamped_deg  = clampf(adjusted_deg, -cfg.angle_limit_deg, cfg.angle_limit_deg);

    float half_span_us = ((float)cfg.max_pulse_us - (float)cfg.min_pulse_us) * 0.5f;
    float pulse_us = (float)cfg.neutral_pulse_us + (clamped_deg / cfg.max_angle_deg) * half_span_us;

    return servo_driver_set_pulse_us(id, pulse_us);
}

esp_err_t servo_driver_get_config(servo_id_t id, servo_config_t *out_cfg) {
    if (id < 0 || id >= SERVO_COUNT || !out_cfg) {
        return ESP_ERR_INVALID_ARG;
    }
    portENTER_CRITICAL(&s_servo_mux);
    bool initialized = s_servos[id].initialized;
    if (initialized) {
        *out_cfg = s_servos[id].cfg;
    }
    portEXIT_CRITICAL(&s_servo_mux);
    return initialized ? ESP_OK : ESP_ERR_INVALID_STATE;
}

esp_err_t servo_driver_set_offset(servo_id_t id, float offset_deg) {
    if (id < 0 || id >= SERVO_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }
    float last_angle = 0.0f;
    bool initialized = false;
    portENTER_CRITICAL(&s_servo_mux);
    initialized = s_servos[id].initialized;
    if (initialized) {
        s_servos[id].cfg.offset_deg = offset_deg;
        last_angle = s_servos[id].last_angle_deg;
    }
    portEXIT_CRITICAL(&s_servo_mux);
    if (!initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    return servo_driver_set_angle(id, last_angle);
}

esp_err_t servo_driver_set_gain(servo_id_t id, float gain) {
    if (id < 0 || id >= SERVO_COUNT || fabsf(gain) < 1e-4f) {
        return ESP_ERR_INVALID_ARG;
    }
    float last_angle = 0.0f;
    bool initialized = false;
    portENTER_CRITICAL(&s_servo_mux);
    initialized = s_servos[id].initialized;
    if (initialized) {
        s_servos[id].cfg.gain = gain;
        last_angle = s_servos[id].last_angle_deg;
    }
    portEXIT_CRITICAL(&s_servo_mux);
    if (!initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    return servo_driver_set_angle(id, last_angle);
}

esp_err_t servo_driver_set_invert(servo_id_t id, bool invert) {
    if (id < 0 || id >= SERVO_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }
    float last_angle = 0.0f;
    bool initialized = false;
    portENTER_CRITICAL(&s_servo_mux);
    initialized = s_servos[id].initialized;
    if (initialized) {
        s_servos[id].cfg.invert = invert;
        last_angle = s_servos[id].last_angle_deg;
    }
    portEXIT_CRITICAL(&s_servo_mux);
    if (!initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    return servo_driver_set_angle(id, last_angle);
}

esp_err_t servo_driver_set_angle_limit(servo_id_t id, float angle_limit_deg) {
    if (id < 0 || id >= SERVO_COUNT || angle_limit_deg <= 0.0f || angle_limit_deg > 90.0f) {
        return ESP_ERR_INVALID_ARG;
    }
    float last_angle = 0.0f;
    bool initialized = false;
    portENTER_CRITICAL(&s_servo_mux);
    initialized = s_servos[id].initialized;
    if (initialized) {
        s_servos[id].cfg.angle_limit_deg = angle_limit_deg;
        last_angle = s_servos[id].last_angle_deg;
    }
    portEXIT_CRITICAL(&s_servo_mux);
    if (!initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    return servo_driver_set_angle(id, last_angle);
}

esp_err_t servo_driver_set_pwm_freq(int pwm_freq_hz) {
    if (pwm_freq_hz < SERVO_MIN_PWM_HZ || pwm_freq_hz > SERVO_MAX_PWM_HZ) {
        return ESP_ERR_INVALID_ARG;
    }
    esp_err_t err = ledc_set_freq(SERVO_SPEED_MODE, SERVO_TIMER_NUM, (uint32_t)pwm_freq_hz);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to update LEDC freq to %d Hz: %s", pwm_freq_hz, esp_err_to_name(err));
        return err;
    }

    float last_angles[SERVO_COUNT] = {0};
    bool initialized[SERVO_COUNT] = {false};

    portENTER_CRITICAL(&s_servo_mux);
    for (int i = 0; i < SERVO_COUNT; i++) {
        s_servos[i].pwm_freq_hz = pwm_freq_hz;
        last_angles[i] = s_servos[i].last_angle_deg;
        initialized[i] = s_servos[i].initialized;
    }
    portEXIT_CRITICAL(&s_servo_mux);

    for (int i = 0; i < SERVO_COUNT; i++) {
        if (initialized[i]) {
            (void)servo_driver_set_angle((servo_id_t)i, last_angles[i]);
        }
    }
    return ESP_OK;
}

int servo_driver_get_pwm_freq(void) {
    int freq = 0;
    portENTER_CRITICAL(&s_servo_mux);
    freq = s_servos[0].pwm_freq_hz;
    portEXIT_CRITICAL(&s_servo_mux);
    return freq;
}
