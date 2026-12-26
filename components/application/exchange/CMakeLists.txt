idf_component_register(
    SRCS
        "od2_exchange.c"
        "od2_trace.c"
        "od2_receipts.c"
        "od2_maintenance.c"
        "od2_supervisor.c"
    INCLUDE_DIRS "include"
    REQUIRES contracts
    PRIV_REQUIRES ipc osal logging)
