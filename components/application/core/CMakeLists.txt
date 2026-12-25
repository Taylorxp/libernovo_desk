idf_component_register(
    SRCS
        "od2_control.c"
    INCLUDE_DIRS "include"
    REQUIRES contracts
    PRIV_REQUIRES osal device domain_services exchange logging preferences)
