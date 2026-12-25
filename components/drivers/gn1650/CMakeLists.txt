idf_component_register(
    SRCS
        "od2_gn1650.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_common
    PRIV_REQUIRES bsp esp_driver_gpio esp_rom freertos)
