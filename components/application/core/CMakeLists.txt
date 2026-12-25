idf_component_register(
    SRCS
        "od2_control.c"
    INCLUDE_DIRS "include"
    REQUIRES contracts esp_common
    PRIV_REQUIRES osal device domain_services exchange logging preferences)
