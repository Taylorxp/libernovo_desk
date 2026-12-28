idf_component_register(
    SRCS
        "desk_service.c"
        "follow_service.c"
        "tof_filter.c"
        "keyboard_service.c"
        "pressure_guard.c"
        "pressure_transaction.c"
        "pressure_signal.c"
        "pressure_calibration.c"
    INCLUDE_DIRS "include"
    REQUIRES contracts
    PRIV_REQUIRES logging osal)
