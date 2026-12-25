idf_component_register(SRCS "coil_math.c" "motor_esp.c" INCLUDE_DIRS "include" REQUIRES board PRIV_REQUIRES esp_driver_mcpwm esp_driver_gpio)
