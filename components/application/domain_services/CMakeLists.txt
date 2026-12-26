idf_component_register(
    SRCS
        "od2_desk_service.c"
        "od2_follow_service.c"
        "od2_tof_filter.c"
        "od2_keyboard.c"
        "od2_pressure_guard.c"
        "od2_pressure_transaction.c"
        "od2_pressure_signal.c"
        "od2_pressure_calibration.c"
    INCLUDE_DIRS "include"
    REQUIRES contracts
    PRIV_REQUIRES logging osal)
