idf_component_register(
    SRCS
        "od2_control.c"
    INCLUDE_DIRS "include"
    REQUIRES contracts
    PRIV_REQUIRES domain_services logging)
