idf_component_register(SRCS "salus_outputs_core.cpp" "salus_outputs_runtime.cpp"
 INCLUDE_DIRS "include" REQUIRES salus_control salus_bus salus_board esp_driver_ledc esp_driver_gpio)
