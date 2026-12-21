idf_component_register(SRCS "salus_sensors_core.cpp" "salus_sensors_runtime.cpp"
 INCLUDE_DIRS "include" REQUIRES salus_board esp_driver_i2c esp_driver_gpio esp_timer freertos)
