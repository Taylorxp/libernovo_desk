idf_component_register(
    SRCS
        "od2_m0603_driver_adapter.c"
        "od2_tof_service.c"
    INCLUDE_DIRS "include"
    REQUIRES contracts esp_common
    PRIV_REQUIRES bsp esp_timer freertos gp2ap04vt logging m0603)
