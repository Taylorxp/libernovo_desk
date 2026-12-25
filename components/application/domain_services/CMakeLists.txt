idf_component_register(
    SRCS
        "od2_desk_service.c"
        "od2_follow_service.c"
        "od2_keyboard.c"
        "od2_pressure_guard.c"
    INCLUDE_DIRS "include"
    REQUIRES contracts
    PRIV_REQUIRES bsp jcb35n logging osal preferences)
