idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS "."
                       REQUIRES imu_driver servo_driver controller telemetry espressif__esp_sysview)
