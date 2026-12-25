idf_component_register(
    SRCS
        "od2_app_stored.c"
        "od2_persist_jobs.c"
    INCLUDE_DIRS "include"
    REQUIRES contracts storage
    PRIV_REQUIRES osal tasks)
