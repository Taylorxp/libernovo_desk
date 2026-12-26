idf_component_register(
    SRCS
        "od2_m0603_driver_adapter.c"
        "od2_motor_console.c"
        "od2_desk_device.c"
        "od2_device_diagnostics.c"
        "od2_keypad_device.c"
        "od2_pressure_device.c"
        "od2_tof_service.c"
    INCLUDE_DIRS "include"
    REQUIRES contracts
    PRIV_REQUIRES osal bsp gp2ap04vt logging m0603 jcb35n gn1650)
