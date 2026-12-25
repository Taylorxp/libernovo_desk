idf_component_register(
    SRCS
        "od2_supervisor.c"
        "od2_work_pool.c"
    INCLUDE_DIRS "include"
    REQUIRES contracts esp_common
    PRIV_REQUIRES esp_timer exchange freertos logging osal)
