idf_component_register(SRCS "bno08x.cpp"
                      INCLUDE_DIRS "include"
                      REQUIRES i2c_bus esp_timer driver)
