idf_component_register(
    SRCS
        "od2_control.c"
    INCLUDE_DIRS "include"
    REQUIRES contracts esp_common
    PRIV_REQUIRES device domain_services esp_system esp_timer exchange freertos heap logging preferences)
