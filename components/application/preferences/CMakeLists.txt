idf_component_register(
    SRCS
        "app_stored.c"
        "app_persist_jobs.c"
    INCLUDE_DIRS "include"
    REQUIRES contracts storage
    PRIV_REQUIRES osal)
