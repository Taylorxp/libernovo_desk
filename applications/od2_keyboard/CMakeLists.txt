# 小桌板应用状态机和唯一驱动注册入口。
idf_component_register(
    SRCS "src/od2_keyboard.c"
    INCLUDE_DIRS "include"
    REQUIRES od2_contracts od2_platform freertos)
