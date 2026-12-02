#include "tuner_cli.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"
#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *TAG = "TUNER";

#define TUNER_NVS_NS      "gimbal_cfg"
#define TUNER_NVS_KEY     "tune_v1"
#define TUNER_NVS_MAGIC   0x474D424CUL // "GMBL"
#define TUNER_NVS_VERSION 1U
#define CLI_LINE_MAX      128

typedef struct {
    uint32_t magic;
    uint32_t version;
    controller_config_t ctrl;
    float servo_offset_deg[SERVO_COUNT];
    float servo_gain[SERVO_COUNT];
    float servo_angle_limit_deg[SERVO_COUNT];
    uint8_t servo_invert[SERVO_COUNT];
    int32_t pwm_freq_hz;
} tuner_saved_cfg_t;

typedef enum {
    AXIS_MASK_ROLL  = 1 << 0,
    AXIS_MASK_PITCH = 1 << 1,
    AXIS_MASK_BOTH  = AXIS_MASK_ROLL | AXIS_MASK_PITCH,
} axis_mask_t;

static tuner_cli_config_t s_cli_cfg = {0};
static bool s_nvs_ready = false;

esp_err_t tuner_nvs_init(void) {
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "Erasing NVS partition (%s)", esp_err_to_name(err));
        err = nvs_flash_erase();
        if (err == ESP_OK) {
            err = nvs_flash_init();
        }
    }
    if (err == ESP_OK) {
        s_nvs_ready = true;
    } else {
        ESP_LOGE(TAG, "nvs_flash_init failed: %s", esp_err_to_name(err));
    }
    return err;
}

bool tuner_nvs_load(controller_config_t *ctrl_cfg,
                    servo_config_t servos[SERVO_COUNT],
                    int *pwm_freq_hz) {
    if (!s_nvs_ready || !ctrl_cfg || !servos || !pwm_freq_hz) {
        return false;
    }

    nvs_handle_t handle;
    esp_err_t err = nvs_open(TUNER_NVS_NS, NVS_READONLY, &handle);
    if (err != ESP_OK) {
        return false;
    }

    tuner_saved_cfg_t saved = {0};
    size_t len = sizeof(saved);
    err = nvs_get_blob(handle, TUNER_NVS_KEY, &saved, &len);
    nvs_close(handle);

    if (err != ESP_OK || len != sizeof(saved) ||
        saved.magic != TUNER_NVS_MAGIC || saved.version != TUNER_NVS_VERSION) {
        return false;
    }

    *ctrl_cfg = saved.ctrl;
    for (int i = 0; i < SERVO_COUNT; i++) {
        servos[i].offset_deg = saved.servo_offset_deg[i];
        if (fabsf(saved.servo_gain[i]) >= 1e-4f) {
            servos[i].gain = saved.servo_gain[i];
        }
        if (saved.servo_angle_limit_deg[i] > 0.0f && saved.servo_angle_limit_deg[i] <= 90.0f) {
            servos[i].angle_limit_deg = saved.servo_angle_limit_deg[i];
        }
        servos[i].invert = (saved.servo_invert[i] != 0);
    }
    if (saved.pwm_freq_hz >= 50 && saved.pwm_freq_hz <= 300) {
        *pwm_freq_hz = (int)saved.pwm_freq_hz;
    }

    ESP_LOGI(TAG, "Loaded saved tune from NVS (PWM=%d Hz, Roll off=%.2f gain=%.2f, Pitch off=%.2f gain=%.2f)",
             *pwm_freq_hz,
             servos[SERVO_AXIS_ROLL].offset_deg, servos[SERVO_AXIS_ROLL].gain,
             servos[SERVO_AXIS_PITCH].offset_deg, servos[SERVO_AXIS_PITCH].gain);
    return true;
}

esp_err_t tuner_nvs_save(void) {
    if (!s_nvs_ready) {
        return ESP_ERR_INVALID_STATE;
    }

    tuner_saved_cfg_t saved = {0};
    saved.magic = TUNER_NVS_MAGIC;
    saved.version = TUNER_NVS_VERSION;
    controller_get_config(&saved.ctrl);

    for (int i = 0; i < SERVO_COUNT; i++) {
        servo_config_t sc = {0};
        esp_err_t err = servo_driver_get_config((servo_id_t)i, &sc);
        if (err != ESP_OK) {
            return err;
        }
        saved.servo_offset_deg[i] = sc.offset_deg;
        saved.servo_gain[i] = sc.gain;
        saved.servo_angle_limit_deg[i] = sc.angle_limit_deg;
        saved.servo_invert[i] = sc.invert ? 1 : 0;
    }
    saved.pwm_freq_hz = servo_driver_get_pwm_freq();

    nvs_handle_t handle;
    esp_err_t err = nvs_open(TUNER_NVS_NS, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_blob(handle, TUNER_NVS_KEY, &saved, sizeof(saved));
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}

esp_err_t tuner_nvs_erase(void) {
    if (!s_nvs_ready) {
        return ESP_ERR_INVALID_STATE;
    }
    nvs_handle_t handle;
    esp_err_t err = nvs_open(TUNER_NVS_NS, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_erase_key(handle, TUNER_NVS_KEY);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        err = ESP_OK;
    }
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}

static void str_to_lower(char *s) {
    for (; *s; s++) {
        *s = (char)tolower((unsigned char)*s);
    }
}

static bool parse_float_arg(const char *s, float *out) {
    if (!s || !*s) {
        return false;
    }
    char *end = NULL;
    float v = strtof(s, &end);
    if (end == s || *end != '\0' || !isfinite(v)) {
        return false;
    }
    *out = v;
    return true;
}

static void print_help(void) {
    printf("\n--- Gimbal Live Tuner CLI ---\n");
    printf("  show                  Print all controller & servo settings\n");
    printf("  set <param> <val>     Set parameter ('set' is optional, e.g. 'r.off 9.5')\n");
    printf("  add <param> <delta>   Nudge parameter by delta (e.g. 'add r.off -0.5')\n");
    printf("  cal                   Re-calibrate stationary gyro bias (~1.5 s)\n");
    printf("  log [0|1]             Pause/resume telemetry logs (no arg toggles)\n");
    printf("  save                  Save current tune to NVS flash\n");
    printf("  defaults              Restore compile-time defaults (RAM only)\n");
    printf("  erase                 Erase saved NVS tune\n");
    printf("\nParameters (prefix 'r.' = roll, 'p.' = pitch, none = both):\n");
    printf("  Servo:  off (offset_deg), gain, limit (1-90), inv (0|1), pwm (50-300 Hz)\n");
    printf("  Ctrl:   kp, kd, tau, lpf, min_hz, beta, d_hz\n\n");
}

static void print_show(void) {
    controller_config_t cc = {0};
    servo_config_t sr = {0};
    servo_config_t sp = {0};
    controller_get_config(&cc);
    (void)servo_driver_get_config(SERVO_AXIS_ROLL, &sr);
    (void)servo_driver_get_config(SERVO_AXIS_PITCH, &sp);
    int pwm = servo_driver_get_pwm_freq();
    bool log_on = s_cli_cfg.get_telemetry_enabled ? s_cli_cfg.get_telemetry_enabled() : false;

    printf("\n--- Current Gimbal Tuning (PWM=%d Hz | log=%d) ---\n", pwm, log_on ? 1 : 0);
    printf("Axis  |   off    gain  limit inv |   kp     kd    tau   lpf  min_hz  beta  d_hz\n");
    printf("------+--------------------------+----------------------------------------------\n");
    printf("Roll  | %6.2f  %5.2f  %5.1f  %d  | %5.2f  %5.3f  %4.2f  %4.1f   %5.2f  %4.2f  %4.1f\n",
           sr.offset_deg, sr.gain, sr.angle_limit_deg, sr.invert ? 1 : 0,
           cc.roll.kp, cc.roll.kd, cc.roll.filter_tau_s, cc.roll.lead_lpf_hz,
           cc.roll.one_euro_min_hz, cc.roll.one_euro_beta, cc.roll.one_euro_d_hz);
    printf("Pitch | %6.2f  %5.2f  %5.1f  %d  | %5.2f  %5.3f  %4.2f  %4.1f   %5.2f  %4.2f  %4.1f\n\n",
           sp.offset_deg, sp.gain, sp.angle_limit_deg, sp.invert ? 1 : 0,
           cc.pitch.kp, cc.pitch.kd, cc.pitch.filter_tau_s, cc.pitch.lead_lpf_hz,
           cc.pitch.one_euro_min_hz, cc.pitch.one_euro_beta, cc.pitch.one_euro_d_hz);
}

static bool apply_ctrl_field(axis_pd_gains_t *g, const char *name, float val, bool is_add) {
    float *field = NULL;
    if (strcmp(name, "kp") == 0) {
        field = &g->kp;
    } else if (strcmp(name, "kd") == 0) {
        field = &g->kd;
    } else if (strcmp(name, "tau") == 0) {
        field = &g->filter_tau_s;
    } else if (strcmp(name, "lpf") == 0) {
        field = &g->lead_lpf_hz;
    } else if (strcmp(name, "min_hz") == 0) {
        field = &g->one_euro_min_hz;
    } else if (strcmp(name, "beta") == 0) {
        field = &g->one_euro_beta;
    } else if (strcmp(name, "d_hz") == 0) {
        field = &g->one_euro_d_hz;
    } else {
        return false;
    }

    float next = is_add ? (*field + val) : val;
    if (strcmp(name, "tau") == 0 && next < 0.01f) {
        next = 0.01f;
    } else if (strcmp(name, "d_hz") == 0 && next < 0.1f) {
        next = 0.1f;
    } else if (strcmp(name, "beta") == 0 && next < 0.0f) {
        next = 0.0f;
    }
    *field = next;
    return true;
}

static bool handle_param_update(const char *raw_param, float val, bool is_add) {
    axis_mask_t mask = AXIS_MASK_BOTH;
    const char *name = raw_param;

    if (strncmp(raw_param, "r.", 2) == 0 || strncmp(raw_param, "roll.", 5) == 0) {
        mask = AXIS_MASK_ROLL;
        name = strchr(raw_param, '.') + 1;
    } else if (strncmp(raw_param, "p.", 2) == 0 || strncmp(raw_param, "pitch.", 6) == 0) {
        mask = AXIS_MASK_PITCH;
        name = strchr(raw_param, '.') + 1;
    }

    // Global PWM frequency
    if (strcmp(name, "pwm") == 0) {
        int cur = servo_driver_get_pwm_freq();
        int next = is_add ? (cur + (int)lroundf(val)) : (int)lroundf(val);
        esp_err_t err = servo_driver_set_pwm_freq(next);
        if (err != ESP_OK) {
            printf("ERR: pwm must be 50..300 Hz (%s)\n", esp_err_to_name(err));
        } else {
            printf("OK: pwm = %d Hz\n", servo_driver_get_pwm_freq());
        }
        return true;
    }

    // Servo parameters: off/offset, gain, limit, inv/invert
    if (strcmp(name, "off") == 0 || strcmp(name, "offset") == 0) {
        for (int i = 0; i < SERVO_COUNT; i++) {
            if ((mask & (1 << i)) == 0) continue;
            servo_config_t sc = {0};
            if (servo_driver_get_config((servo_id_t)i, &sc) == ESP_OK) {
                float next = is_add ? (sc.offset_deg + val) : val;
                if (next < -90.0f) next = -90.0f;
                if (next > 90.0f) next = 90.0f;
                (void)servo_driver_set_offset((servo_id_t)i, next);
                printf("OK: %s.off = %.2f deg\n", (i == SERVO_AXIS_ROLL) ? "r" : "p", next);
            }
        }
        return true;
    }

    if (strcmp(name, "gain") == 0) {
        for (int i = 0; i < SERVO_COUNT; i++) {
            if ((mask & (1 << i)) == 0) continue;
            servo_config_t sc = {0};
            if (servo_driver_get_config((servo_id_t)i, &sc) == ESP_OK) {
                float next = is_add ? (sc.gain + val) : val;
                esp_err_t err = servo_driver_set_gain((servo_id_t)i, next);
                if (err != ESP_OK) {
                    printf("ERR: invalid gain %.3f\n", next);
                } else {
                    printf("OK: %s.gain = %.3f\n", (i == SERVO_AXIS_ROLL) ? "r" : "p", next);
                }
            }
        }
        return true;
    }

    if (strcmp(name, "limit") == 0) {
        for (int i = 0; i < SERVO_COUNT; i++) {
            if ((mask & (1 << i)) == 0) continue;
            servo_config_t sc = {0};
            if (servo_driver_get_config((servo_id_t)i, &sc) == ESP_OK) {
                float next = is_add ? (sc.angle_limit_deg + val) : val;
                esp_err_t err = servo_driver_set_angle_limit((servo_id_t)i, next);
                if (err != ESP_OK) {
                    printf("ERR: limit must be 1..90 deg\n");
                } else {
                    printf("OK: %s.limit = %.1f deg\n", (i == SERVO_AXIS_ROLL) ? "r" : "p", next);
                }
            }
        }
        return true;
    }

    if (strcmp(name, "inv") == 0 || strcmp(name, "invert") == 0) {
        if (is_add) {
            printf("ERR: use 'set %s 0|1' for invert\n", raw_param);
            return true;
        }
        bool inv = (fabsf(val) >= 0.5f);
        for (int i = 0; i < SERVO_COUNT; i++) {
            if ((mask & (1 << i)) == 0) continue;
            (void)servo_driver_set_invert((servo_id_t)i, inv);
            printf("OK: %s.inv = %d\n", (i == SERVO_AXIS_ROLL) ? "r" : "p", inv ? 1 : 0);
        }
        return true;
    }

    // Controller parameters
    controller_config_t cc = {0};
    controller_get_config(&cc);
    bool matched = false;
    if (mask & AXIS_MASK_ROLL) {
        matched |= apply_ctrl_field(&cc.roll, name, val, is_add);
    }
    if (mask & AXIS_MASK_PITCH) {
        matched |= apply_ctrl_field(&cc.pitch, name, val, is_add);
    }
    if (matched) {
        (void)controller_set_config(&cc);
        if (mask & AXIS_MASK_ROLL) {
            printf("OK: r.%s updated (kp=%.2f kd=%.3f tau=%.2f lpf=%.1f min_hz=%.2f beta=%.2f d_hz=%.1f)\n",
                   name, cc.roll.kp, cc.roll.kd, cc.roll.filter_tau_s, cc.roll.lead_lpf_hz,
                   cc.roll.one_euro_min_hz, cc.roll.one_euro_beta, cc.roll.one_euro_d_hz);
        }
        if (mask & AXIS_MASK_PITCH) {
            printf("OK: p.%s updated (kp=%.2f kd=%.3f tau=%.2f lpf=%.1f min_hz=%.2f beta=%.2f d_hz=%.1f)\n",
                   name, cc.pitch.kp, cc.pitch.kd, cc.pitch.filter_tau_s, cc.pitch.lead_lpf_hz,
                   cc.pitch.one_euro_min_hz, cc.pitch.one_euro_beta, cc.pitch.one_euro_d_hz);
        }
        return true;
    }

    return false;
}

static void apply_defaults(void) {
    controller_config_t def_cc = {0};
    controller_get_default_config(&def_cc);
    (void)controller_set_config(&def_cc);

    for (int i = 0; i < SERVO_COUNT; i++) {
        (void)servo_driver_set_offset((servo_id_t)i, s_cli_cfg.default_servos[i].offset_deg);
        (void)servo_driver_set_gain((servo_id_t)i, s_cli_cfg.default_servos[i].gain);
        (void)servo_driver_set_angle_limit((servo_id_t)i, s_cli_cfg.default_servos[i].angle_limit_deg);
        (void)servo_driver_set_invert((servo_id_t)i, s_cli_cfg.default_servos[i].invert);
    }
    if (s_cli_cfg.default_pwm_freq_hz >= 50 && s_cli_cfg.default_pwm_freq_hz <= 300) {
        (void)servo_driver_set_pwm_freq(s_cli_cfg.default_pwm_freq_hz);
    }
    printf("OK: restored compile-time defaults (run 'save' to persist or 'erase' to clear NVS)\n");
    print_show();
}

static void process_line(char *line) {
    char *tokens[4] = {0};
    int argc = 0;
    char *saveptr = NULL;
    for (char *tok = strtok_r(line, " \t", &saveptr);
         tok != NULL && argc < 4;
         tok = strtok_r(NULL, " \t", &saveptr)) {
        str_to_lower(tok);
        tokens[argc++] = tok;
    }

    if (argc == 0) {
        return;
    }

    const char *cmd = tokens[0];

    if (strcmp(cmd, "help") == 0 || strcmp(cmd, "?") == 0) {
        print_help();
    } else if (strcmp(cmd, "show") == 0 || strcmp(cmd, "status") == 0) {
        print_show();
    } else if (strcmp(cmd, "cal") == 0) {
        if (s_cli_cfg.request_gyro_cal) {
            printf("OK: gyro calibration requested - hold base stationary (~1.5 s)...\n");
            s_cli_cfg.request_gyro_cal();
        }
    } else if (strcmp(cmd, "log") == 0) {
        if (s_cli_cfg.set_telemetry_enabled && s_cli_cfg.get_telemetry_enabled) {
            bool next = !s_cli_cfg.get_telemetry_enabled();
            if (argc >= 2) {
                next = (strcmp(tokens[1], "1") == 0 || strcmp(tokens[1], "on") == 0);
            }
            s_cli_cfg.set_telemetry_enabled(next);
            printf("OK: telemetry log = %s\n", next ? "ON" : "OFF");
        }
    } else if (strcmp(cmd, "save") == 0) {
        esp_err_t err = tuner_nvs_save();
        if (err == ESP_OK) {
            printf("OK: saved current tune to NVS flash\n");
        } else {
            printf("ERR: failed to save to NVS (%s)\n", esp_err_to_name(err));
        }
    } else if (strcmp(cmd, "defaults") == 0) {
        apply_defaults();
    } else if (strcmp(cmd, "erase") == 0) {
        esp_err_t err = tuner_nvs_erase();
        if (err == ESP_OK) {
            printf("OK: erased saved NVS tune\n");
        } else {
            printf("ERR: failed to erase NVS (%s)\n", esp_err_to_name(err));
        }
    } else if (strcmp(cmd, "set") == 0 || strcmp(cmd, "add") == 0) {
        bool is_add = (strcmp(cmd, "add") == 0);
        float val = 0.0f;
        if (argc < 3 || !parse_float_arg(tokens[2], &val)) {
            printf("Usage: %s <param> <number>  (type 'help' for params)\n", cmd);
        } else if (!handle_param_update(tokens[1], val, is_add)) {
            printf("ERR: unknown parameter '%s' (type 'help')\n", tokens[1]);
        }
    } else if (argc == 2) {
        // Shorthand: '<param> <val>' without typing 'set'
        float val = 0.0f;
        if (parse_float_arg(tokens[1], &val) && handle_param_update(tokens[0], val, false)) {
            return;
        }
        printf("ERR: unknown command '%s' (type 'help')\n", cmd);
    } else {
        printf("ERR: unknown command '%s' (type 'help')\n", cmd);
    }
}

static void tuner_cli_task(void *pvParameters) {
    char line[CLI_LINE_MAX];
    size_t len = 0;
    bool prev_cr = false;

    printf("\nTuner CLI ready - type 'help' (tip: 'log 0' pauses telemetry while typing)\n> ");
    fflush(stdout);

    while (1) {
        uint8_t ch = 0;
        int n = usb_serial_jtag_read_bytes(&ch, 1, pdMS_TO_TICKS(200));
        if (n <= 0) {
            continue;
        }

        if (ch == '\n' && prev_cr) {
            prev_cr = false;
            continue;
        }
        prev_cr = (ch == '\r');

        if (ch == '\r' || ch == '\n') {
            printf("\n");
            line[len] = '\0';
            if (len > 0) {
                process_line(line);
                len = 0;
            }
            printf("> ");
            fflush(stdout);
        } else if (ch == '\b' || ch == 0x7F) {
            if (len > 0) {
                len--;
                printf("\b \b");
                fflush(stdout);
            }
        } else if (ch >= 0x20 && ch < 0x7F) {
            if (len < (CLI_LINE_MAX - 1)) {
                line[len++] = (char)ch;
                putchar((int)ch);
                fflush(stdout);
            }
        }
    }
}

esp_err_t tuner_cli_start(const tuner_cli_config_t *cfg) {
    if (!cfg) {
        return ESP_ERR_INVALID_ARG;
    }
    s_cli_cfg = *cfg;

    if (!usb_serial_jtag_is_driver_installed()) {
        usb_serial_jtag_driver_config_t usb_cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
        usb_cfg.rx_buffer_size = 256;
        usb_cfg.tx_buffer_size = 512;
        esp_err_t err = usb_serial_jtag_driver_install(&usb_cfg);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "usb_serial_jtag_driver_install failed: %s", esp_err_to_name(err));
            return err;
        }
        usb_serial_jtag_vfs_use_driver();
    }

    BaseType_t ok = xTaskCreate(tuner_cli_task, "tuner_cli", 4096, NULL, 2, NULL);
    return (ok == pdPASS) ? ESP_OK : ESP_ERR_NO_MEM;
}
