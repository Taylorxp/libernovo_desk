# 档位位置和键盘速度参数的 NVS 持久化。
idf_component_register(
    SRCS "src/od2_app_stored.c"
    INCLUDE_DIRS "include"
    REQUIRES od2_contracts nvs_flash)
