idf_component_register(SRCS "salus_ppm.cpp" "salus_rc_policy.cpp" "salus_rc_runtime.cpp"
 INCLUDE_DIRS "include" PRIV_REQUIRES salus_board esp_driver_rmt esp_driver_gpio esp_timer freertos)
