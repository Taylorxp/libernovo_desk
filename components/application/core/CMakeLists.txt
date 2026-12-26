idf_component_register(
    SRCS
        "od2_control.c"
        "od2_command_history.c"
        "od2_tof_filter.c"
        "od2_gear.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "."
    REQUIRES contracts
    PRIV_REQUIRES domain_services logging)
