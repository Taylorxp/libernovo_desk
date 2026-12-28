idf_component_register(
    SRCS
        "drv_gn1650.c"
    INCLUDE_DIRS "include"
    REQUIRES contracts
    PRIV_REQUIRES bsp logging)
