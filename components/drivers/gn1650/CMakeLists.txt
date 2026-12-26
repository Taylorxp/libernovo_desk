idf_component_register(
    SRCS
        "od2_gn1650.c"
    INCLUDE_DIRS "include"
    REQUIRES contracts
    PRIV_REQUIRES bsp logging)
