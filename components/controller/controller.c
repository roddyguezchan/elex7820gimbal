#include "controller.h"
#include "servo_driver.h"
#include "freertos/FreeRTOS.h"
#include "esp_timer.h"
#include "esp_log.h"
#include <math.h>

static const char *TAG = "CTRL";

typedef struct {
    float angle_est;
    float gyro_filt;
    float oe_x_prev;
    float oe_dx_prev;
} axis_state_t;

static const controller_config_t s_default_cfg = {
    .roll = {
        .kp              = 1.0f,
        .kd              = 0.015f,
        .filter_tau_s    = 0.80f,
        .lead_lpf_hz     = 12.0f,
        .one_euro_min_hz = 2.0f,
        .one_euro_beta   = 0.08f,
        .one_euro_d_hz   = 2.0f,
    },
    .pitch = {
        .kp              = 1.0f,
        .kd              = 0.015f,
        .filter_tau_s    = 0.80f,
        .lead_lpf_hz     = 12.0f,
        .one_euro_min_hz = 2.0f,
        .one_euro_beta   = 0.08f,
        .one_euro_d_hz   = 2.0f,
    },
};

static portMUX_TYPE s_cfg_mux = portMUX_INITIALIZER_UNLOCKED;
static controller_config_t s_cfg = {0};

static bool s_initialized = false;
static bool s_state_seeded = false;
static int64_t s_last_us = 0;
static axis_state_t s_roll = {0};
static axis_state_t s_pitch = {0};

static float lpf_alpha(float cutoff_hz, float dt) {
    if (cutoff_hz <= 0.0f) {
        return 1.0f;
    }
    float rc = 1.0f / (2.0f * (float)M_PI * cutoff_hz);
    return dt / (rc + dt);
}

static float accel_trust_weight(float accel_norm_g) {
    if (accel_norm_g <= 0.0f) {
        return 1.0f;
    }
    float dev = fabsf(accel_norm_g - 1.0f);
    const float full_trust_dev = 0.05f; // Within +/-0.05g of 1g: full accel weight
    const float zero_trust_dev = 0.25f; // Beyond +/-0.25g: pure gyro integration
    if (dev <= full_trust_dev) {
        return 1.0f;
    }
    if (dev >= zero_trust_dev) {
        return 0.0f;
    }
    return 1.0f - (dev - full_trust_dev) / (zero_trust_dev - full_trust_dev);
}

static float update_axis(axis_state_t *st,
                         const axis_pd_gains_t *cfg,
                         float accel_angle,
                         float gyro_dps,
                         float accel_weight,
                         float target_deg,
                         float dt) {
    // 1. dt-invariant complementary filter with accelerometer-magnitude gating
    float tau = (cfg->filter_tau_s > 0.0f) ? cfg->filter_tau_s : 0.80f;
    float base_alpha = tau / (tau + dt);
    float alpha = 1.0f - (1.0f - base_alpha) * accel_weight;
    st->angle_est = alpha * (st->angle_est + gyro_dps * dt) + (1.0f - alpha) * accel_angle;

    // 2. Low-pass filtered gyro rate for predictive velocity lead
    float g_alpha = lpf_alpha(cfg->lead_lpf_hz, dt);
    st->gyro_filt += g_alpha * (gyro_dps - st->gyro_filt);

    // 3. Base-mounted feedforward leveling + filtered lead compensation
    float err = target_deg - st->angle_est;
    float raw_cmd = cfg->kp * err - cfg->kd * st->gyro_filt;

    // 4. One-Euro adaptive output filter (smooth at rest, minimal lag during fast tilts)
    if (cfg->one_euro_min_hz <= 0.0f) {
        st->oe_x_prev = raw_cmd;
        st->oe_dx_prev = 0.0f;
        return raw_cmd;
    }

    float dx = (raw_cmd - st->oe_x_prev) / dt;
    float a_d = lpf_alpha(cfg->one_euro_d_hz, dt);
    st->oe_dx_prev += a_d * (dx - st->oe_dx_prev);

    float cutoff_hz = cfg->one_euro_min_hz + cfg->one_euro_beta * fabsf(st->oe_dx_prev);
    float a_x = lpf_alpha(cutoff_hz, dt);
    st->oe_x_prev += a_x * (raw_cmd - st->oe_x_prev);
    return st->oe_x_prev;
}

void controller_get_default_config(controller_config_t *out_config) {
    if (out_config) {
        *out_config = s_default_cfg;
    }
}

void controller_get_config(controller_config_t *out_config) {
    if (!out_config) {
        return;
    }
    portENTER_CRITICAL(&s_cfg_mux);
    *out_config = s_initialized ? s_cfg : s_default_cfg;
    portEXIT_CRITICAL(&s_cfg_mux);
}

esp_err_t controller_set_config(const controller_config_t *config) {
    if (!config) {
        return ESP_ERR_INVALID_ARG;
    }
    portENTER_CRITICAL(&s_cfg_mux);
    s_cfg = *config;
    portEXIT_CRITICAL(&s_cfg_mux);
    return ESP_OK;
}

esp_err_t controller_init(const controller_config_t *config) {
    controller_config_t init_cfg = config ? *config : s_default_cfg;
    portENTER_CRITICAL(&s_cfg_mux);
    s_cfg = init_cfg;
    s_state_seeded = false;
    s_last_us = 0;
    s_roll = (axis_state_t){0};
    s_pitch = (axis_state_t){0};
    s_initialized = true;
    portEXIT_CRITICAL(&s_cfg_mux);

    ESP_LOGI(TAG, "Controller initialized (Roll Kp=%.2f Kd=%.3f tau=%.2fs 1E=%.1fHz/%.2f | Pitch Kp=%.2f Kd=%.3f tau=%.2fs 1E=%.1fHz/%.2f)",
             init_cfg.roll.kp, init_cfg.roll.kd, init_cfg.roll.filter_tau_s, init_cfg.roll.one_euro_min_hz, init_cfg.roll.one_euro_beta,
             init_cfg.pitch.kp, init_cfg.pitch.kd, init_cfg.pitch.filter_tau_s, init_cfg.pitch.one_euro_min_hz, init_cfg.pitch.one_euro_beta);
    return ESP_OK;
}

void controller_reset(void) {
    portENTER_CRITICAL(&s_cfg_mux);
    s_state_seeded = false;
    s_last_us = 0;
    s_roll = (axis_state_t){0};
    s_pitch = (axis_state_t){0};
    portEXIT_CRITICAL(&s_cfg_mux);
}

void controller_update(const imu_measurement_t *imu, float target_roll_deg, float target_pitch_deg) {
    if (!s_initialized || !imu || !imu->is_valid) {
        return;
    }

    controller_config_t cfg;
    portENTER_CRITICAL(&s_cfg_mux);
    cfg = s_cfg;
    bool seeded = s_state_seeded;
    portEXIT_CRITICAL(&s_cfg_mux);

    int64_t now_us = (imu->timestamp_us > 0) ? imu->timestamp_us : esp_timer_get_time();
    if (!seeded) {
        s_last_us = now_us;
        s_roll.angle_est  = imu->roll;
        s_roll.gyro_filt  = 0.0f;
        s_pitch.angle_est = imu->pitch;
        s_pitch.gyro_filt = 0.0f;

        float init_roll_cmd  = cfg.roll.kp  * (target_roll_deg  - s_roll.angle_est);
        float init_pitch_cmd = cfg.pitch.kp * (target_pitch_deg - s_pitch.angle_est);
        s_roll.oe_x_prev   = init_roll_cmd;
        s_roll.oe_dx_prev  = 0.0f;
        s_pitch.oe_x_prev  = init_pitch_cmd;
        s_pitch.oe_dx_prev = 0.0f;

        portENTER_CRITICAL(&s_cfg_mux);
        s_state_seeded = true;
        portEXIT_CRITICAL(&s_cfg_mux);

        servo_driver_set_angle(SERVO_AXIS_ROLL, init_roll_cmd);
        servo_driver_set_angle(SERVO_AXIS_PITCH, init_pitch_cmd);
        return;
    }

    float dt = (float)(now_us - s_last_us) / 1000000.0f;
    s_last_us = now_us;
    if (dt <= 0.0f || dt > 0.1f) {
        dt = 0.01f;
    }

    float accel_weight = accel_trust_weight(imu->accel_norm_g);

    float roll_cmd  = update_axis(&s_roll,  &cfg.roll,  imu->roll,  imu->gyro_x, accel_weight, target_roll_deg,  dt);
    float pitch_cmd = update_axis(&s_pitch, &cfg.pitch, imu->pitch, imu->gyro_y, accel_weight, target_pitch_deg, dt);

    servo_driver_set_angle(SERVO_AXIS_ROLL, roll_cmd);
    servo_driver_set_angle(SERVO_AXIS_PITCH, pitch_cmd);
}
