idf_component_register(
    SRCS
        "od2_control.c"
        "od2_command_traits.c"
        "od2_control_settings.c"
        "od2_command_history.c"
        "od2_operation.c"
        "od2_gear.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "."
    REQUIRES contracts
    PRIV_REQUIRES domain_services logging)
