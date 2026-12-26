idf_component_register(
    SRCS
        "src/core/od2_task_manager.c"
        "src/core/od2_task_table.c"
        "src/core/od2_task_owners.c"
        "src/core/od2_task_diagnostics.c"
        "src/control_task/od2_control_task.c"
        "src/service_pool/od2_work_pool.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "src/core"
    REQUIRES contracts osal
    PRIV_REQUIRES access exchange logging core domain_services device preferences m0603)
