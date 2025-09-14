idf_component_register(SRCS "mpu9250.c"
                      INCLUDE_DIRS "include"
                      REQUIRES i2c_bus esp_timer)
