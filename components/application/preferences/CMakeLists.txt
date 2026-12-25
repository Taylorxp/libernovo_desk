idf_component_register(
    SRCS
        "od2_app_stored.c"
        "od2_persist_jobs.c"
    INCLUDE_DIRS "include"
    REQUIRES contracts esp_common storage
    PRIV_REQUIRES freertos nvs_flash tasks)
