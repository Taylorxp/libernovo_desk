# M0603B223 驱动组件复用旧工程 UART 协议、回零和反馈实现。
idf_component_register(
    SRCS "drv_m0603b223_motor.c" "od2_m0603_link.c" "od2_m0603_config.c"
    INCLUDE_DIRS "include"
    REQUIRES od2_platform m0603b223_protocol nvs_flash freertos esp_timer)
