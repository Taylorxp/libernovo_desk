idf_component_register(
    SRCS
        "od2_config_store.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_common
    PRIV_REQUIRES nvs_flash)
