# 通用配置域版本和用户修改位持久化。
idf_component_register(
    SRCS "src/od2_config_store.c"
    INCLUDE_DIRS "include"
    REQUIRES nvs_flash)
