#include <stdio.h>
#include "unity.h"

void app_main(void)
{
    printf("\n#### Running controller & IMU unit tests ####\n\n");
    UNITY_BEGIN();
    unity_run_all_tests();
    UNITY_END();

    printf("\n#### Interactive Unity menu (type '*' for all, '[controller]', '[imu]', or test #) ####\n\n");
    unity_run_menu();
}
