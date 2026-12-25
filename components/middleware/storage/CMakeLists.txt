idf_component_register(
    SRCS
        "od2_config_store.c"
        "storage_backend_nvs.c"
    INCLUDE_DIRS "include"
    REQUIRES contracts
    PRIV_REQUIRES nvs_flash)
