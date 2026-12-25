idf_component_register(
    SRCS
        "od2_gn1650.c"
    INCLUDE_DIRS "include"
    REQUIRES contracts
    PRIV_REQUIRES esp_common bsp esp_driver_gpio esp_rom freertos logging)
