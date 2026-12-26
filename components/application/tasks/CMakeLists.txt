idf_component_register(
    SRCS
        "od2_supervisor.c"
        "od2_control_task.c"
        "od2_task_manager.c"
        "od2_work_pool.c"
    INCLUDE_DIRS "include"
    REQUIRES contracts osal
    PRIV_REQUIRES exchange logging core domain_services device preferences)
