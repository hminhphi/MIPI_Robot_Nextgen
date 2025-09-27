idf_component_register(SRCS "cas5600.cpp"
                      INCLUDE_DIRS "include"
                      REQUIRES  "i2c_bus"         
                                "espressif__esp_simplefoc"
)
