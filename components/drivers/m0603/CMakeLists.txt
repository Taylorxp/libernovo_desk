idf_component_register(
    SRCS
        "drv_m0603b223_motor.c"
        "m0603b223_proto.c"
        "od2_m0603_config.c"
        "od2_m0603_link.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "."
    REQUIRES contracts esp_common
    PRIV_REQUIRES bsp esp_timer freertos logging osal storage)
