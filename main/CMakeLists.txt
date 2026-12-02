idf_component_register(SRCS "main.c" "tuner_cli.c"
                       INCLUDE_DIRS "."
                       REQUIRES imu_driver servo_driver controller telemetry espressif__esp_sysview nvs_flash esp_driver_usb_serial_jtag)
