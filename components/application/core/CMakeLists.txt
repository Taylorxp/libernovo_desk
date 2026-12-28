idf_component_register(
    SRCS
        "app_control.c"
        "command_traits.c"
        "app_control_settings.c"
        "command_history.c"
        "operation.c"
        "gear.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "."
    REQUIRES contracts
    PRIV_REQUIRES domain_services logging)
