idf_component_register(
    SRCS
        "od2_exchange.c"
    INCLUDE_DIRS "include"
    REQUIRES contracts
    PRIV_REQUIRES freertos)
