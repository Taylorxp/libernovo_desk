idf_component_register(
    SRCS
        "app_exchange.c"
        "app_trace.c"
        "app_receipts.c"
        "app_maintenance.c"
        "app_supervisor.c"
    INCLUDE_DIRS "include"
    REQUIRES contracts
    PRIV_REQUIRES ipc osal logging)
