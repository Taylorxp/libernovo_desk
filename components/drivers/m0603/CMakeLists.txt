idf_component_register(
    SRCS
        "drv_m0603b223_motor.c"
        "m0603_assist.c"
        "m0603_mode.c"
        "m0603_homing.c"
        "m0603_feedback.c"
        "m0603_motion.c"
        "m0603_monitor.c"
        "m0603_config_sync.c"
        "m0603_transport.c"
        "m0603_link_mailbox.c"
        "m0603_config_jobs.c"
        "m0603b223_proto.c"
        "od2_m0603_config.c"
        "od2_m0603_link.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "."
    REQUIRES contracts
    PRIV_REQUIRES bsp logging osal storage)
