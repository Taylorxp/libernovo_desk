idf_component_register(
    SRCS
        "app_maintenance.c"
        "app_supervisor.c"
    INCLUDE_DIRS "include"
    REQUIRES contracts
    PRIV_REQUIRES exchange ipc logging osal
)
