idf_component_register(SRCS "i2c3.c" "encoders.c" "i2c3_port_esp.c" INCLUDE_DIRS "include"
                       REQUIRES esp_driver_gpio esp_hw_support esp_rom
                       PRIV_REQUIRES board)
