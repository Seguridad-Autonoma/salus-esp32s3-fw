idf_component_register(SRCS "salus_runtime.cpp" INCLUDE_DIRS "include"
 REQUIRES salus_protocol salus_control salus_outputs salus_config salus_sensors salus_rc esp_timer freertos)
