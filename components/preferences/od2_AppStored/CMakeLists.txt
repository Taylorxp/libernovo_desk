# 应用配置和用户修改位的 NVS 持久化。
idf_component_register(
    SRCS "src/od2_app_stored.c" "src/od2_persist_jobs.c"
    INCLUDE_DIRS "include"
    REQUIRES od2_contracts od2_config_store PRIV_REQUIRES od2_work_pool nvs_flash freertos)
