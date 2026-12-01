idf_component_register(SRCS "controller.c"
                       INCLUDE_DIRS "include"
                       REQUIRES imu_driver servo_driver
                       PRIV_REQUIRES esp_timer)
