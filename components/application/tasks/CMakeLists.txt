idf_component_register(
    SRCS
        "src/core/od2_task_manager.c"
        "src/core/od2_task_table.c"
        "src/core/od2_task_owners.c"
        "src/core/od2_task_diagnostics.c"
        "src/control_task/od2_control_task.c"
        "src/control_task/od2_control_schedule.c"
        "src/service_pool/od2_work_pool.c"
        "src/io_tasks/od2_motor_task.c"
        "src/io_tasks/od2_tof_task.c"
        "src/io_tasks/od2_usb_task.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "src/core" "src/io_tasks"
    REQUIRES contracts osal
    PRIV_REQUIRES access exchange logging core domain_services device preferences)
