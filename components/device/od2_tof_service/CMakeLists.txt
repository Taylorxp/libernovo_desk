# GP2AP04VT 采样服务，失败时降级且不阻塞其他模块。
idf_component_register(
    SRCS "src/od2_tof_service.c"
    INCLUDE_DIRS "include"
    REQUIRES od2_contracts od2_tof od2_platform freertos esp_timer)
