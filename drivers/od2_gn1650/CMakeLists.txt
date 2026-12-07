# GN1650 三数码管和六按键板驱动。
idf_component_register(
    SRCS "od2_gn1650.c"
    INCLUDE_DIRS "include"
    REQUIRES od2_platform freertos esp_driver_gpio esp_rom)
