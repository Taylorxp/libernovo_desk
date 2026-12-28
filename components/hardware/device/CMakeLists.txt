idf_component_register(
    SRCS
        "m0603_device_adapter.c"
        "motor_console.c"
        "desk_device.c"
        "device_diagnostics.c"
        "keypad_device.c"
        "pressure_device.c"
        "tof_service.c"
    INCLUDE_DIRS "include"
    REQUIRES contracts
    PRIV_REQUIRES osal bsp gp2ap04vt logging m0603 jcb35n gn1650)
