# 2-Axis Self-Leveling Gimbal Platform

Final project for **ELEX 7820 — Real-Time Embedded Systems**.

An ESP32-S3 / FreeRTOS real-time stabilization system that keeps a 2-axis platform (Roll and Pitch) level using an interrupt-driven MPU6050 IMU, a complementary filter + PD controller, and hardware LEDC PWM servo control.

---

## Hardware & Pinout

- **MCU:** ESP32-S3 (160 MHz, ESP-IDF)
- **IMU:** MPU6050 (I2C address `0x68`, 100 kHz I2C, 100 Hz Data Ready interrupt, ~20 Hz DLPF)
- **Servos:** 2× Emax ES9051 (50 Hz, 14-bit LEDC PWM, 600–2400 µs pulse range, ±60° software limit)

| Signal | GPIO | Notes |
| --- | --- | --- |
| MPU6050 `INT` | `GPIO 1` | Active-LOW 50 µs pulse, falling-edge ISR (`100 Hz`) |
| MPU6050 `SDA` | `GPIO 42` | I2C0 data (external pull-up) |
| MPU6050 `SCL` | `GPIO 2` | I2C0 clock (external pull-up) |
| Roll Servo PWM | `GPIO 40` | LEDC Channel 0 (`50 Hz`) |
| Pitch Servo PWM | `GPIO 41` | LEDC Channel 1 (`50 Hz`) |

---

## Software Architecture

### Repository Layout

```text
elex7820gimbal/
├── main/
│   └── main.c                  # Initialization, GPIO ISR, FreeRTOS tasks & queues, SystemView config
└── components/
    ├── imu_driver/             # MPU6050 I2C driver, angle/rate decoding, I2C bus recovery
    ├── controller/             # Complementary filter (α = 0.96) + PD control loop
    ├── servo_driver/           # LEDC 50 Hz / 14-bit PWM servo abstraction with trim & clamping
    └── telemetry/              # Serial logging of IMU roll, pitch, and gyro rates
```

### Real-Time Task & Dataflow Design

The system uses a priority-ordered, interrupt-driven pipeline so sensor acquisition and control are never blocked by serial logging:

```text
MPU6050 DRDY ISR (GPIO 1, 100 Hz)
  └─► Task Notification ─► sensor_task (priority 5)
                             ├── Reads 14 bytes from MPU6050 over I2C0
                             ├── Bus recovery (imu_recover + controller_reset) on 50 ms timeout or 3 errors
                             ├── s_ctrl_queue (depth 4) ─► control_task (priority 4)
                             │                               └── Complementary filter + PD ─► LEDC servos
                             └── s_imu_queue (depth 10) ─► telemetry_task (priority 3)
                                                             └── ESP_LOGI output every ~50 ms (20 Hz)
```

---

## Building & Flashing

Requires **ESP-IDF** (tested with v6.1.1) or the **VS Code ESP-IDF Extension**.

```bash
idf.py set-target esp32s3
idf.py build flash monitor
```

In VS Code, select target `esp32s3` and your serial/JTAG port in the bottom status bar and click **Build, Flash and Monitor**.

