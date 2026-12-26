idf_component_register(
    SRCS
        "app_main.c"
        "od2_task_table.c"
        "od2_task_owners.c"
    PRIV_REQUIRES access bsp contracts device domain_services exchange logging m0603 osal storage tasks)
