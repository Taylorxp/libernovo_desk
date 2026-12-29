idf_component_register(
    SRCS
        "src/core/app_task_manager.c"
        "src/core/app_task_table.c"
        "src/core/app_task_owners.c"
        "src/core/app_task_diagnostics.c"
        "src/control_task/app_control_task.c"
        "src/control_task/app_control_schedule.c"
        "src/service_pool/app_work_pool.c"
        "src/io_tasks/app_motor_task.c"
        "src/io_tasks/app_tof_task.c"
        "src/io_tasks/app_usb_task.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "src/core" "src/io_tasks"
    REQUIRES contracts osal
    PRIV_REQUIRES access exchange governance logging core domain_services device preferences)
