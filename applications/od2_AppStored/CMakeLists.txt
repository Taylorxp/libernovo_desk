# 应用配置和用户修改位的 NVS 持久化。
idf_component_register(
    SRCS "src/od2_app_stored.c"
    INCLUDE_DIRS "include"
    REQUIRES od2_contracts od2_config_store nvs_flash)
