idf_component_register(
    SRCS
        "od2_supervisor.c"
        "od2_work_pool.c"
    INCLUDE_DIRS "include"
    REQUIRES contracts
    PRIV_REQUIRES exchange logging osal)
