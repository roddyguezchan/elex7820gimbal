#include "controller.h"
#include "servo_driver.h"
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

static controller_config_t s_cfg = {
    .roll = {
        .kp              = 1.0f,
        .kd              = 0.0f,
        .filter_tau_s    = 0.80f,
        .lead_lpf_hz     = 12.0f,
        .one_euro_min_hz = 2.0f,
        .one_euro_beta   = 0.40f,
        .one_euro_d_hz   = 2.0f,
    },
    .pitch = {
        .kp              = 1.0f,
        .kd              = 0.015f,
        .filter_tau_s    = 0.80f,
        .lead_lpf_hz     = 12.0f,
        .one_euro_min_hz = 2.0f,
        .one_euro_beta   = 0.40f,
        .one_euro_d_hz   = 2.0f,
    },
};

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

esp_err_t controller_init(const controller_config_t *config) {
    if (config) {
        s_cfg = *config;
    }
    s_state_seeded = false;
    s_last_us = 0;
    s_roll = (axis_state_t){0};
    s_pitch = (axis_state_t){0};
    s_initialized = true;
    ESP_LOGI(TAG, "Controller initialized (Roll Kp=%.2f Kd=%.3f tau=%.2fs 1E=%.1fHz/%.2f | Pitch Kp=%.2f Kd=%.3f tau=%.2fs 1E=%.1fHz/%.2f)",
             s_cfg.roll.kp, s_cfg.roll.kd, s_cfg.roll.filter_tau_s, s_cfg.roll.one_euro_min_hz, s_cfg.roll.one_euro_beta,
             s_cfg.pitch.kp, s_cfg.pitch.kd, s_cfg.pitch.filter_tau_s, s_cfg.pitch.one_euro_min_hz, s_cfg.pitch.one_euro_beta);
    return ESP_OK;
}

void controller_reset(void) {
    s_state_seeded = false;
    s_last_us = 0;
    s_roll = (axis_state_t){0};
    s_pitch = (axis_state_t){0};
}

void controller_update(const imu_measurement_t *imu, float target_roll_deg, float target_pitch_deg) {
    if (!s_initialized || !imu || !imu->is_valid) {
        return;
    }

    int64_t now_us = (imu->timestamp_us > 0) ? imu->timestamp_us : esp_timer_get_time();
    if (!s_state_seeded) {
        s_last_us = now_us;
        s_roll.angle_est  = imu->roll;
        s_roll.gyro_filt  = 0.0f;
        s_pitch.angle_est = imu->pitch;
        s_pitch.gyro_filt = 0.0f;

        float init_roll_cmd  = s_cfg.roll.kp  * (target_roll_deg  - s_roll.angle_est);
        float init_pitch_cmd = s_cfg.pitch.kp * (target_pitch_deg - s_pitch.angle_est);
        s_roll.oe_x_prev   = init_roll_cmd;
        s_roll.oe_dx_prev  = 0.0f;
        s_pitch.oe_x_prev  = init_pitch_cmd;
        s_pitch.oe_dx_prev = 0.0f;

        s_state_seeded = true;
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

    float roll_cmd  = update_axis(&s_roll,  &s_cfg.roll,  imu->roll,  imu->gyro_x, accel_weight, target_roll_deg,  dt);
    float pitch_cmd = update_axis(&s_pitch, &s_cfg.pitch, imu->pitch, imu->gyro_y, accel_weight, target_pitch_deg, dt);

    servo_driver_set_angle(SERVO_AXIS_ROLL, roll_cmd);
    servo_driver_set_angle(SERVO_AXIS_PITCH, pitch_cmd);
}
